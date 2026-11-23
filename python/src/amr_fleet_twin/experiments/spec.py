"""Experiment specs (``experiments/*.json``, format ``amrtwin-experiment`` v1) and their expansion into runs.

An experiment is a base scenario plus a parameter matrix and a list of seeds::

    {"format": "amrtwin-experiment", "format_version": 1, "id": "e1",
     "base": "scenarios/base_w1.json", "overrides": {"duration_s": 3600},
     "matrix": {"robots": [2, 4, 8], "traffic.enabled": [false, true]},
     "seeds": [1, 2, 3], "plot": {"x": "robots", "series": "traffic.enabled"}}

Every combination of matrix values (dotted keys into the scenario) is run once per seed. Each run gets a fully
resolved scenario file (format ``amrtwin-scenario`` v1), so a run can be repeated without the experiment spec.
"""

from __future__ import annotations

import copy
import hashlib
import itertools
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..paths import REPO_ROOT

EXPERIMENT_FORMAT = "amrtwin-experiment"
SCENARIO_FORMAT = "amrtwin-scenario"
FORMAT_VERSION = 1


class ExperimentError(ValueError):
    """An experiment spec or its base scenario is malformed."""


@dataclass(frozen=True)
class Run:
    run_id: str
    params: dict[str, Any]
    seed: int
    scenario: dict[str, Any] = field(compare=False)

    @property
    def condition(self) -> tuple:
        """Matrix values without the seed (runs of one condition differ only by seed)."""
        return tuple(sorted(self.params.items()))


@dataclass(frozen=True)
class Experiment:
    id: str
    title: str
    base_path: Path
    base: dict[str, Any]
    overrides: dict[str, Any]
    matrix: dict[str, list[Any]]
    seeds: list[int]
    plot: dict[str, Any]
    raw: dict[str, Any]
    source_path: Path | None = None

    def runs(self) -> list[Run]:
        return expand(self)


def sha256_file(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sha256_json(data: Any) -> str:
    return hashlib.sha256(dumps(data).encode("utf-8")).hexdigest()


def dumps(data: Any) -> str:
    """Stable text form (LF, 2-space indent)."""
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def set_dotted(target: dict, key: str, value: Any) -> None:
    """Set target["a"]["b"] for key "a.b", creating intermediate objects."""
    parts = key.split(".")
    node = target
    for part in parts[:-1]:
        child = node.get(part)
        if child is None:
            child = node[part] = {}
        elif not isinstance(child, dict):
            raise ExperimentError(f"{key}: '{part}' is not an object in the scenario")
        node = child
    node[parts[-1]] = value


def get_dotted(source: dict, key: str, default: Any = None) -> Any:
    node: Any = source
    for part in key.split("."):
        if not isinstance(node, dict) or part not in node:
            return default
        node = node[part]
    return node


def _format_value(value: Any) -> str:
    if isinstance(value, bool):
        return "on" if value else "off"
    return str(value).replace("/", "_").replace("\\", "_").replace(".json", "")


def run_id(params: dict[str, Any], seed: int) -> str:
    parts = [f"{key.replace('.', '_')}-{_format_value(value)}" for key, value in params.items()]
    return "__".join([*parts, f"seed-{seed}"])


def parse_experiment(data: dict, base: dict, base_path: Path, source_path: Path | None = None) -> Experiment:
    if data.get("format") != EXPERIMENT_FORMAT or data.get("format_version") != FORMAT_VERSION:
        raise ExperimentError(f"expected format {EXPERIMENT_FORMAT} v{FORMAT_VERSION}")
    if base.get("format") != SCENARIO_FORMAT or base.get("format_version") != FORMAT_VERSION:
        raise ExperimentError(f"{base_path}: base is not a {SCENARIO_FORMAT} v{FORMAT_VERSION} file")
    exp_id = data.get("id")
    if not isinstance(exp_id, str) or not exp_id:
        raise ExperimentError("id: required")
    matrix = data.get("matrix", {})
    if not isinstance(matrix, dict) or any(not isinstance(v, list) or not v for v in matrix.values()):
        raise ExperimentError("matrix: object of non-empty value lists")
    seeds = data.get("seeds", [1])
    if not isinstance(seeds, list) or not seeds or any(not isinstance(s, int) or isinstance(s, bool) for s in seeds):
        raise ExperimentError("seeds: non-empty list of integers")
    if len(set(seeds)) != len(seeds):
        raise ExperimentError("seeds: duplicates")
    return Experiment(
        id=exp_id,
        title=data.get("title", exp_id),
        base_path=base_path,
        base=base,
        overrides=data.get("overrides", {}),
        matrix=matrix,
        seeds=seeds,
        plot=data.get("plot", {}),
        raw=data,
        source_path=source_path,
    )


def load_experiment(path: Path) -> Experiment:
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8"))
    base_path = REPO_ROOT / data.get("base", "")
    if not base_path.is_file():
        raise ExperimentError(f"base scenario not found: {data.get('base')}")
    base = json.loads(base_path.read_text(encoding="utf-8"))
    return parse_experiment(data, base, base_path, path)


def expand(experiment: Experiment) -> list[Run]:
    """All runs: matrix combinations in spec order (first key slowest), each with every seed."""
    keys = list(experiment.matrix)
    runs: list[Run] = []
    for values in itertools.product(*(experiment.matrix[k] for k in keys)):
        params = dict(zip(keys, values))
        for seed in experiment.seeds:
            scenario = copy.deepcopy(experiment.base)
            for key, value in experiment.overrides.items():
                set_dotted(scenario, key, value)
            for key, value in params.items():
                set_dotted(scenario, key, value)
            scenario["seed"] = seed
            rid = run_id(params, seed)
            scenario["id"] = f"{experiment.id}__{rid}"
            runs.append(Run(rid, params, seed, scenario))
    ids = [r.run_id for r in runs]
    if len(set(ids)) != len(ids):
        raise ExperimentError("run ids collide (matrix values that format the same)")
    return runs
