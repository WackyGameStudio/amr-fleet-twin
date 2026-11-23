"""Command line: plan, run and summarize batch experiments.

    uv run python -m amr_fleet_twin.experiments plan ../experiments/e1.json
    uv run python -m amr_fleet_twin.experiments run ../experiments/e1.json [--ue-root D:/UE_5.8] [--workers 3] [--tag name]
    uv run python -m amr_fleet_twin.experiments summarize ../results/e1/<tag>
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from ..paths import repo_relative
from .analysis import report
from .runner import find_editor_cmd, run_experiment
from .spec import ExperimentError, load_experiment


def cmd_plan(args) -> int:
    experiment = load_experiment(Path(args.spec))
    runs = experiment.runs()
    print(f"{experiment.id}: {len(runs)} runs ({' x '.join(str(len(v)) for v in experiment.matrix.values())} conditions x {len(experiment.seeds)} seeds)")
    for run in runs:
        print(f"  {run.run_id}")
    return 0


def cmd_run(args) -> int:
    experiment = load_experiment(Path(args.spec))
    editor = find_editor_cmd(args.ue_root)
    print(f"{experiment.id}: {len(experiment.runs())} runs on {args.workers} worker(s)", flush=True)
    out_dir = run_experiment(experiment, editor, args.workers, args.tag)
    outputs = report(out_dir)
    print(f"results: {repo_relative(out_dir)}")
    print(outputs["md"].read_text(encoding="utf-8"))
    return 0


def cmd_summarize(args) -> int:
    outputs = report(Path(args.result_dir))
    for name, path in outputs.items():
        print(f"{name}: {repo_relative(path)}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m amr_fleet_twin.experiments", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("plan", help="list the runs of an experiment spec")
    p.add_argument("spec")
    p.set_defaults(func=cmd_plan)
    p = sub.add_parser("run", help="run an experiment headless in Unreal Engine")
    p.add_argument("spec")
    p.add_argument("--ue-root", help="engine folder (default: UE_ROOT environment variable)")
    p.add_argument("--workers", type=int, default=3, help="engine processes in parallel (default 3)")
    p.add_argument("--tag", help="result folder name (default: UTC timestamp)")
    p.set_defaults(func=cmd_run)
    p = sub.add_parser("summarize", help="rebuild summary.csv / summary.md / plots of a result folder")
    p.add_argument("result_dir")
    p.set_defaults(func=cmd_summarize)
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (ExperimentError, FileNotFoundError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
