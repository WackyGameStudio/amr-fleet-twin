"""Run an experiment headless in Unreal Engine and record a manifest.

For each run a resolved scenario file is written; the runs are split over a few worker processes, each one
``UnrealEditor-Cmd -run=TwinFleetSim -Batch=<batch.json>`` (the engine starts once per worker, the fleet simulation
itself takes seconds per simulated hour). Output layout::

    results/<experiment>/<tag>/
        manifest.json         spec, inputs (hashes), git state, engine version, runs, batches, wall times
        scenarios/<run>.json  resolved scenario per run
        kpi/<run>.json        KPI report per run (format amrtwin-kpi v1)
        logs/worker<k>.log    engine output per worker
"""

from __future__ import annotations

import datetime as dt
import json
import os
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

from ..paths import REPO_ROOT, repo_relative
from .spec import Experiment, Run, dumps, sha256_file, sha256_json

MANIFEST_FORMAT = "amrtwin-experiment-manifest"
UPROJECT = REPO_ROOT / "AmrFleetTwin.uproject"
RESULTS_DIR = REPO_ROOT / "results"


@dataclass
class Batch:
    worker: int
    runs: list[Run]
    path: Path
    log: Path


def find_editor_cmd(ue_root: str | None) -> Path:
    """UnrealEditor-Cmd from --ue-root, the UE_ROOT environment variable or the default install folder."""
    candidates = [ue_root, os.environ.get("UE_ROOT"), r"C:\Program Files\Epic Games\UE_5.8"]
    for root in candidates:
        if not root:
            continue
        exe = Path(root) / "Engine" / "Binaries" / "Win64" / "UnrealEditor-Cmd.exe"
        if exe.is_file():
            return exe
    raise FileNotFoundError("UnrealEditor-Cmd.exe not found: pass --ue-root or set UE_ROOT to the engine folder")


def engine_version(editor_cmd: Path) -> str | None:
    version_file = editor_cmd.parents[2] / "Build" / "Build.version"
    try:
        data = json.loads(version_file.read_text(encoding="utf-8"))
        return f"{data['MajorVersion']}.{data['MinorVersion']}.{data['PatchVersion']}"
    except (OSError, KeyError, ValueError):
        return None


def git_state(path: Path) -> dict:
    """Commit and dirty flag of the repository at path (commit None if there is none yet)."""

    def git(*args: str) -> str | None:
        try:
            out = subprocess.run(["git", "-C", str(path), *args], capture_output=True, text=True, timeout=30)
        except (OSError, subprocess.TimeoutExpired):
            return None
        return out.stdout.strip() if out.returncode == 0 else None

    commit = git("rev-parse", "HEAD")
    status = git("status", "--porcelain")
    return {"commit": commit, "dirty": bool(status) if status is not None else None}


def split_batches(runs: list[Run], workers: int) -> list[list[Run]]:
    """Round-robin over the runs sorted by robot count (largest first), so workers finish together."""
    ordered = sorted(runs, key=lambda r: -int(r.scenario.get("robots", 1)))
    workers = max(1, min(workers, len(ordered)))
    return [ordered[k::workers] for k in range(workers)]


def prepare(experiment: Experiment, out_dir: Path, workers: int) -> list[Batch]:
    for sub in ("scenarios", "kpi", "logs"):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)
    runs = experiment.runs()
    for run in runs:
        (out_dir / "scenarios" / f"{run.run_id}.json").write_text(dumps(run.scenario), encoding="utf-8", newline="\n")
    batches = []
    for worker, chunk in enumerate(split_batches(runs, workers)):
        path = out_dir / f"batch{worker}.json"
        entries = [
            {"scenario": str(out_dir / "scenarios" / f"{r.run_id}.json"), "out": str(out_dir / "kpi" / f"{r.run_id}.json")}
            for r in chunk
        ]
        path.write_text(dumps({"runs": entries}), encoding="utf-8", newline="\n")
        batches.append(Batch(worker, chunk, path, out_dir / "logs" / f"worker{worker}.log"))
    return batches


def launch(batches: list[Batch], editor_cmd: Path) -> list[dict]:
    """Start one engine process per batch and wait for all of them."""
    procs = []
    for batch in batches:
        command = [
            str(editor_cmd), str(UPROJECT), "-run=TwinFleetSim", f"-Batch={batch.path}",
            "-NoTwinBridge", "-unattended", "-nullrhi", "-nosplash", "-stdout", "-FullStdOutLogOutput",
        ]
        log = open(batch.log, "w", encoding="utf-8", errors="replace")
        procs.append((batch, subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, cwd=REPO_ROOT), log, time.monotonic()))
    results = []
    for batch, proc, log, start in procs:
        code = proc.wait()
        log.close()
        results.append({"worker": batch.worker, "runs": len(batch.runs), "exit_code": code,
                         "wall_s": round(time.monotonic() - start, 1), "log": repo_relative(batch.log)})
    return results


def run_experiment(experiment: Experiment, editor_cmd: Path, workers: int = 3, tag: str | None = None) -> Path:
    tag = tag or dt.datetime.now(dt.timezone.utc).strftime("%Y%m%d-%H%M%S")
    out_dir = RESULTS_DIR / experiment.id / tag
    start = time.monotonic()
    batches = prepare(experiment, out_dir, workers)
    batch_results = launch(batches, editor_cmd)
    for batch in batches:
        batch.path.unlink(missing_ok=True)  # absolute paths of this machine; the manifest keeps the run list

    runs = []
    for batch in batches:
        for run in batch.runs:
            kpi = out_dir / "kpi" / f"{run.run_id}.json"
            scenario = out_dir / "scenarios" / f"{run.run_id}.json"
            runs.append({
                "run_id": run.run_id,
                "params": run.params,
                "seed": run.seed,
                "worker": batch.worker,
                "scenario": repo_relative(scenario),
                "scenario_sha256": sha256_file(scenario),
                "kpi": repo_relative(kpi),
                "status": "ok" if kpi.is_file() else "failed",
            })
    runs.sort(key=lambda r: [r["run_id"]])
    layouts = sorted({r.scenario.get("layout") for b in batches for r in b.runs if r.scenario.get("layout")})
    robots = sorted({r.scenario.get("robot") for b in batches for r in b.runs if r.scenario.get("robot")})
    manifest = {
        "format": MANIFEST_FORMAT,
        "format_version": 1,
        "experiment": experiment.raw,
        "spec": repo_relative(experiment.source_path) if experiment.source_path else None,
        "spec_sha256": sha256_json(experiment.raw),
        "base_scenario": repo_relative(experiment.base_path),
        "base_scenario_sha256": sha256_file(experiment.base_path),
        "tag": tag,
        "created_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "git": {
            "amr-fleet-twin": git_state(REPO_ROOT),
            "twin-core": git_state(REPO_ROOT / "Plugins" / "TwinCore"),
        },
        "engine": {"version": engine_version(editor_cmd), "commandlet": "TwinFleetSim"},
        "inputs": {
            **{p: sha256_file(REPO_ROOT / p) for p in layouts if (REPO_ROOT / p).is_file()},
            **{p: sha256_file(REPO_ROOT / p) for p in robots if (REPO_ROOT / p).is_file()},
        },
        "runs": runs,
        "batches": batch_results,
        "wall_s": round(time.monotonic() - start, 1),
    }
    (out_dir / "manifest.json").write_text(dumps(manifest), encoding="utf-8", newline="\n")
    return out_dir
