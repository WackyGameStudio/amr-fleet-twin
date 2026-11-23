"""Command line: generate, validate and preview warehouse layouts.

    uv run python -m amr_fleet_twin.layout gen              # all presets -> layouts/<id>.json
    uv run python -m amr_fleet_twin.layout check            # validate layouts/*.json
    uv run python -m amr_fleet_twin.layout preview w1_base  # docs/images/layout_<id>.png
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from ..paths import DOCS_IMAGES_DIR, LAYOUTS_DIR, repo_relative
from .generate import PRESETS, dumps, generate
from .preview import save_preview
from .schema import LayoutFormatError, load_layout, parse_layout, validate_layout


def _resolve(value: str) -> Path:
    path = Path(value)
    return path if path.suffix == ".json" or path.exists() else LAYOUTS_DIR / f"{value}.json"


def cmd_gen(args) -> int:
    names = args.preset or sorted(PRESETS)
    for name in names:
        if name not in PRESETS:
            print(f"unknown preset '{name}' (known: {', '.join(sorted(PRESETS))})", file=sys.stderr)
            return 2
        data = generate(PRESETS[name])
        problems = validate_layout(parse_layout(data))
        if problems:
            print(f"FAIL {name}: " + "; ".join(problems))
            return 1
        path = LAYOUTS_DIR / f"{name}.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(dumps(data), encoding="utf-8", newline="\n")
        print(f"wrote {repo_relative(path)}: {len(data['nodes'])} nodes, {len(data['edges'])} edges, {len(data['racks'])} obstacles")
    return 0


def cmd_check(args) -> int:
    paths = [_resolve(v) for v in args.layout] if args.layout else sorted(LAYOUTS_DIR.glob("*.json"))
    ok = True
    for path in paths:
        try:
            layout = load_layout(path)
        except (OSError, LayoutFormatError) as exc:
            print(f"FAIL {path}: {exc}")
            ok = False
            continue
        length = sum(layout.edge_length(e) for e in layout.edges)
        print(
            f"ok   {repo_relative(path)}: '{layout.id}', {len(layout.nodes)} nodes, {len(layout.edges)} edges "
            f"({length:.0f} m), pickups {len(layout.nodes_of_kind('pickup'))}, stations {len(layout.stations)}, docks {len(layout.docks)}"
        )
    return 0 if ok else 1


def cmd_preview(args) -> int:
    for value in args.layout or [p.stem for p in sorted(LAYOUTS_DIR.glob("*.json"))]:
        layout = load_layout(_resolve(value))
        out = Path(args.out) if args.out else DOCS_IMAGES_DIR / f"layout_{layout.id}.png"
        print(f"wrote {repo_relative(save_preview(layout, out, args.px_per_m))}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(prog="python -m amr_fleet_twin.layout", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    gen = sub.add_parser("gen", help="generate preset layouts")
    gen.add_argument("preset", nargs="*")
    gen.set_defaults(func=cmd_gen)
    check = sub.add_parser("check", help="validate layout files")
    check.add_argument("layout", nargs="*")
    check.set_defaults(func=cmd_check)
    preview = sub.add_parser("preview", help="render top-view PNGs")
    preview.add_argument("layout", nargs="*")
    preview.add_argument("--out")
    preview.add_argument("--px-per-m", type=float, default=24.0)
    preview.set_defaults(func=cmd_preview)
    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
