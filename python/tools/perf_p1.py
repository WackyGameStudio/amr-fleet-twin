"""P1 scale / performance runs: frame and tick times of the UE twin for several robot counts and time scales.

Each run starts the game offscreen with -AmrPerf (see Source/AmrFleetTwin/Private/AmrPerfRecorder.h), which records
frame time, stat-unit thread times and the fleet subsystem's tick breakdown, writes a JSON report and exits.

Usage (from python/):
    uv run python tools/perf_p1.py --ue-root D:/EpicGames/UE_5.8 --label before
    uv run python tools/perf_p1.py --ue-root D:/EpicGames/UE_5.8 --label after      # after a change, same tag
    uv run python tools/perf_p1.py --summarize --tag 20261123                       # table + chart of all labels

Output: results/p1/<tag>/<label>/r<robots>_x<scale>.json, results/p1/<tag>/summary.md, results/p1/<tag>/frame_ms.png
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

from amr_fleet_twin.paths import REPO_ROOT, repo_relative

METRICS = [
    ("frames", "frame_ms", "frame"),
    ("frames", "game_ms", "game thread"),
    ("frames", "render_ms", "render thread"),
    ("frames", "gpu_ms", "GPU"),
    ("fleet_tick", "sim_ms", "sim step"),
    ("fleet_tick", "visuals_ms", "visuals"),
    ("fleet_tick", "debug_draw_ms", "debug draw"),
]


def run(args: argparse.Namespace, out_dir: Path) -> None:
    ue = Path(args.ue_root) / "Engine" / "Binaries" / "Win64" / "UnrealEditor.exe"
    if not ue.exists():
        raise SystemExit(f"{ue} not found")
    out_dir.mkdir(parents=True, exist_ok=True)
    for robots in args.robots:
        for scale in args.time_scales:
            report = out_dir / f"r{robots}_x{scale:g}.json"
            command = [str(ue), str(REPO_ROOT / "AmrFleetTwin.uproject"), "-game", "-RenderOffscreen", "-ResX=1600", "-ResY=900",
                       "-nosound", "-unattended", f"-AmrScenario={args.scenario}", f"-AmrRobots={robots}", f"-AmrTimeScale={scale:g}",
                       "-AmrNoLink", f"-AmrPerf={args.seconds:g}", f"-AmrPerfWarmup={args.warmup:g}", f"-AmrPerfOut={report}", *args.extra]
            print(f"{args.label}: {robots} robots x{scale:g} ...", end=" ", flush=True)
            subprocess.run(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=args.seconds + args.warmup + 240, check=False)
            if not report.exists():
                print("no report")
                continue
            data = json.loads(report.read_text(encoding="utf-8"))
            frames = data["frames"]["frame_ms"]
            print(f"frame mean {frames['mean']:.2f} ms p95 {frames['p95']:.2f} ms, sim {data['fleet_tick']['sim_ms']['mean']:.2f} ms")


def summarize(tag_dir: Path) -> str:
    rows = []
    for report in sorted(tag_dir.glob("*/r*_x*.json")):
        data = json.loads(report.read_text(encoding="utf-8"))
        rows.append((report.parent.name, data))
    if not rows:
        raise SystemExit(f"no reports under {tag_dir}")
    rows.sort(key=lambda item: (item[0], item[1]["time_scale"], item[1]["robots"]))
    first = rows[0][1]
    lines = [
        f"# P1 performance ({tag_dir.name})",
        "",
        f"GPU {first['gpu']} ({first['rhi']}), {first['width']}x{first['height']} offscreen, layout {first['layout']}, "
        f"traffic {'on' if first['traffic'] else 'off'}, safety {first['safety']}, debug draw {'on' if first['draw_paths'] else 'off'}. "
        "Mean / p95 in ms per frame; frame rate limits lifted.",
        "",
        "| label | robots | x | frame mean | frame p95 | game | render | GPU | sim step | visuals | debug draw | steps/frame | fps |",
        "| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for label, data in rows:
        f, t = data["frames"], data["fleet_tick"]
        lines.append(
            f"| {label} | {data['robots']} | {data['time_scale']:g} | {f['frame_ms']['mean']:.2f} | {f['frame_ms']['p95']:.2f} | "
            f"{f['game_ms']['mean']:.2f} | {f['render_ms']['mean']:.2f} | {f['gpu_ms']['mean']:.2f} | {t['sim_ms']['mean']:.2f} | "
            f"{t['visuals_ms']['mean']:.2f} | {t['debug_draw_ms']['mean']:.2f} | {t['steps']['mean']:.2f} | {1000.0 / f['frame_ms']['mean']:.0f} |"
        )
    text = "\n".join(lines) + "\n"
    (tag_dir / "summary.md").write_text(text, encoding="utf-8", newline="\n")
    _plot(tag_dir, rows)
    return text


def _plot(tag_dir: Path, rows: list[tuple[str, dict]]) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    scales = sorted({data["time_scale"] for _, data in rows})
    labels = sorted({label for label, _ in rows})
    panels = [("frames", "frame_ms", "frame time (ms)"), ("frames", "game_ms", "game thread (ms)")]
    figure, axes = plt.subplots(len(panels), len(scales), figsize=(5.5 * len(scales), 3.6 * len(panels)), squeeze=False)
    for row, (group, key, title) in enumerate(panels):
        for axis, scale in zip(axes[row], scales):
            for label in labels:
                points = sorted((d["robots"], d[group][key]["mean"], d[group][key]["p95"]) for l, d in rows
                                if l == label and d["time_scale"] == scale)
                if not points:
                    continue
                xs = [p[0] for p in points]
                line = axis.plot(xs, [p[1] for p in points], marker="o", label=f"{label} mean")[0]
                axis.plot(xs, [p[2] for p in points], marker="x", linestyle="--", color=line.get_color(), alpha=0.6, label=f"{label} p95")
            if key == "frame_ms":
                axis.axhline(1000.0 / 60.0, color="gray", linewidth=0.8, linestyle=":")
                axis.text(xs[0], 1000.0 / 60.0, " 60 fps", va="bottom", fontsize=8, color="gray")
            axis.set_ylim(bottom=0)
            axis.set_title(f"{title}, time scale x{scale:g}")
            axis.set_xlabel("robots")
            axis.grid(alpha=0.3)
            axis.legend(fontsize=7)
    figure.tight_layout()
    figure.savefig(tag_dir / "frame_ms.png", dpi=110)
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ue-root", help="engine folder (contains Engine/Binaries/Win64/UnrealEditor.exe)")
    parser.add_argument("--tag", default=datetime.now().strftime("%Y%m%d"))
    parser.add_argument("--label", default="before", help="run set name (before / after ...)")
    parser.add_argument("--scenario", default="scenarios/p1_w2.json")
    parser.add_argument("--robots", type=int, nargs="+", default=[25, 50, 100])
    parser.add_argument("--time-scales", type=float, nargs="+", default=[1.0, 8.0])
    parser.add_argument("--seconds", type=float, default=20.0, help="recorded seconds per run")
    parser.add_argument("--warmup", type=float, default=8.0, help="game seconds before recording")
    parser.add_argument("--summarize", action="store_true", help="only rebuild summary.md / frame_ms.png")
    parser.add_argument("extra", nargs="*", help="extra UE arguments (after --)")
    args = parser.parse_args()
    tag_dir = REPO_ROOT / "results" / "p1" / args.tag
    if not args.summarize:
        if not args.ue_root:
            parser.error("--ue-root is required to run")
        run(args, tag_dir / args.label)
    print(summarize(tag_dir))
    print(f"summary: {repo_relative(tag_dir / 'summary.md')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
