"""Aggregate the KPI reports of an experiment: mean and spread over seeds per condition, tables and plots."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..paths import REPO_ROOT
from .spec import get_dotted

# Reported metrics: (key, dotted path in the KPI report, label, format)
METRICS: list[tuple[str, str, str, str]] = [
    ("throughput", "orders.throughput_per_hour", "주문/h", "{:.1f}"),
    ("per_robot", "orders.throughput_per_robot_hour", "로봇당 주문/h", "{:.1f}"),
    ("cycle_s", "orders.mean_cycle_s", "평균 사이클 s", "{:.0f}"),
    ("productive", "productive_fraction", "생산 시간 비율", "{:.0%}"),
    ("wait_fraction", "traffic_control.wait_fraction", "교통 대기 비율", "{:.0%}"),
    ("deadlocks", "traffic_control.deadlocks", "교착", "{:.1f}"),
    ("protective_h", "safety.protective_stops_per_hour", "보호 정지/h", "{:.0f}"),
    ("interventions_h", "safety.interventions_per_hour", "수동 개입/h", "{:.1f}"),
    ("collisions", "traffic_control.collisions", "겹침", "{:.1f}"),
    ("min_distance", "safety.min_center_distance_m", "최소 중심 거리 m", "{:.2f}"),
    ("warning", "safety.warning_fraction", "감속 시간 비율", "{:.0%}"),
    ("worker_stops_h", "workers.protective_stops_per_hour", "작업자 보호 정지/h", "{:.0f}"),
    ("worker_contacts", "workers.contacts", "작업자 접촉", "{:.1f}"),
    ("worker_close_h", "workers.close_calls_per_hour", "근접(<0.3 m)/h", "{:.0f}"),
    ("worker_gap", "workers.min_gap_m", "작업자 최소 이격 m", "{:.2f}"),
]

# Default table columns (the CSV always has every metric).
DEFAULT_TABLE = ["throughput", "per_robot", "productive", "wait_fraction", "deadlocks", "protective_h", "interventions_h", "collisions", "min_distance"]


# Plot axis labels (ASCII: the default matplotlib font has no Hangul glyphs).
PLOT_LABELS = {
    "throughput": "orders / h",
    "productive": "productive time fraction",
    "per_robot": "orders / robot / h",
    "protective_h": "protective stops / h",
    "worker_stops_h": "stops caused by workers / h",
    "worker_contacts": "worker contacts per run",
    "warning": "slowed time fraction",
}


@dataclass
class Stat:
    mean: float
    std: float
    n: int
    values: list[float]


@dataclass
class Condition:
    params: dict[str, Any]
    seeds: list[int]
    stats: dict[str, Stat]
    hashes: list[str]


def stat(values: list[float]) -> Stat:
    n = len(values)
    mean = sum(values) / n if n else float("nan")
    std = math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1)) if n > 1 else 0.0
    return Stat(mean, std, n, values)


def load_manifest(result_dir: Path) -> dict:
    return json.loads((Path(result_dir) / "manifest.json").read_text(encoding="utf-8"))


def summarize(manifest: dict, root: Path = REPO_ROOT) -> list[Condition]:
    """One entry per matrix condition (spec order), statistics over its seeds; failed runs are skipped."""
    matrix_keys = list(manifest["experiment"].get("matrix", {}))
    groups: dict[tuple, list[tuple[dict, dict]]] = {}
    order: list[tuple] = []
    for run in manifest["runs"]:
        if run.get("status") != "ok":
            continue
        kpi = json.loads((root / run["kpi"]).read_text(encoding="utf-8"))
        key = tuple(run["params"].get(k) for k in matrix_keys)
        if key not in groups:
            groups[key] = []
            order.append(key)
        groups[key].append((run, kpi))

    def sort_key(key: tuple) -> list:
        values = manifest["experiment"]["matrix"]
        return [values[k].index(v) if v in values[k] else 0 for k, v in zip(matrix_keys, key)]

    conditions = []
    for key in sorted(order, key=sort_key):
        entries = groups[key]
        stats = {}
        for name, path, _, _ in METRICS:
            values = [float(v) for _, kpi in entries if isinstance(v := get_dotted(kpi, path), (int, float))]
            stats[name] = stat(values)
        conditions.append(
            Condition(
                params=dict(zip(matrix_keys, key)),
                seeds=[run["seed"] for run, _ in entries],
                stats=stats,
                hashes=[kpi.get("trajectory_hash", "") for _, kpi in entries],
            )
        )
    return conditions


def _param_text(value: Any) -> str:
    if isinstance(value, bool):
        return "on" if value else "off"
    return str(value)


def write_csv(conditions: list[Condition], path: Path) -> None:
    if not conditions:
        return
    keys = list(conditions[0].params)
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow([*keys, "seeds", *[f"{name}_{s}" for name, *_ in METRICS for s in ("mean", "std")]])
        for c in conditions:
            row = [*(_param_text(c.params[k]) for k in keys), len(c.seeds)]
            for name, *_ in METRICS:
                s = c.stats[name]
                row += [f"{s.mean:.6g}", f"{s.std:.6g}"] if s.n else ["", ""]
            writer.writerow(row)


def markdown_table(conditions: list[Condition], metrics: list[str] | None = None) -> str:
    """Mean ± std per condition (std omitted for a single seed)."""
    if not conditions:
        return "(no completed runs)\n"
    chosen = [m for m in METRICS if metrics is None or m[0] in metrics]
    keys = list(conditions[0].params)
    header = [*(k.split(".")[0] for k in keys), *[label for _, _, label, _ in chosen]]
    lines = ["| " + " | ".join(header) + " |", "| " + " | ".join(["---:"] * len(header)) + " |"]
    for c in conditions:
        cells = [_param_text(c.params[k]) for k in keys]
        for name, _, _, fmt in chosen:
            s = c.stats[name]
            if not s.n:
                cells.append("-")
            elif s.n > 1 and s.std > 0 and "%" not in fmt:
                cells.append(f"{fmt.format(s.mean)} ± {fmt.format(s.std)}")
            else:
                cells.append(fmt.format(s.mean))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def plot(conditions: list[Condition], x: str, series: str | None, metric: str, path: Path, title: str) -> Path | None:
    """Line plot of a metric over x, one line per series value, error bars = std over seeds."""
    if not conditions:
        return None
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6.4, 4.0), dpi=150)
    groups: dict[Any, list[Condition]] = {}
    for c in conditions:
        groups.setdefault(c.params.get(series) if series else None, []).append(c)
    for value, items in groups.items():
        items = sorted(items, key=lambda c: c.params[x])
        xs = [c.params[x] for c in items]
        ys = [c.stats[metric].mean for c in items]
        es = [c.stats[metric].std for c in items]
        name = f"{series.split('.')[0]} {_param_text(value)}" if series else None
        ax.errorbar(xs, ys, yerr=es, marker="o", capsize=3, label=name)
    ax.set_xlabel(x)
    ax.set_ylabel(PLOT_LABELS.get(metric, metric))
    ax.set_title(title, fontsize=10)
    ax.grid(alpha=0.3)
    ax.set_xticks(sorted({c.params[x] for c in conditions}))
    if series:
        ax.legend()
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
    return path


def report(result_dir: Path, root: Path = REPO_ROOT) -> dict[str, Path]:
    """summary.csv, summary.md and plots for an experiment result folder."""
    result_dir = Path(result_dir)
    manifest = load_manifest(result_dir)
    conditions = summarize(manifest, root)
    outputs = {"csv": result_dir / "summary.csv", "md": result_dir / "summary.md"}
    write_csv(conditions, outputs["csv"])

    exp = manifest["experiment"]
    failed = [r["run_id"] for r in manifest["runs"] if r.get("status") != "ok"]
    git = manifest.get("git", {})
    lines = [
        f"# {exp.get('title', exp['id'])}",
        "",
        f"- 질문: {exp.get('question', '-')}",
        f"- 기본 시나리오: `{manifest['base_scenario']}` · 시드 {exp.get('seeds')} · 실행 {len(manifest['runs'])}회 (실패 {len(failed)})",
        f"- 엔진 {manifest['engine'].get('version')} · amr-fleet-twin {_short(git.get('amr-fleet-twin'))} · twin-core {_short(git.get('twin-core'))}",
        f"- 입력 해시: " + ", ".join(f"`{p}` {h[:12]}" for p, h in manifest.get("inputs", {}).items()),
        f"- 소요 {manifest.get('wall_s')} s (워커 {len(manifest.get('batches', []))}개)",
        "",
        markdown_table(conditions, exp.get("table", DEFAULT_TABLE)).rstrip(),
        "",
        "값은 시드 평균 ± 표준편차 (비율은 평균만). 겹침 = 로봇 풋프린트가 서로 겹친 횟수.",
        "",
    ]
    plot_cfg = exp.get("plot", {})
    x = plot_cfg.get("x")
    if x:
        series = plot_cfg.get("series")
        for metric in plot_cfg.get("metrics", ["throughput", "productive"]):
            path = result_dir / f"{metric}.png"
            if plot(conditions, x, series, metric, path, f"{exp['id']}: {metric}"):
                outputs[metric] = path
                lines.append(f"![{metric}]({path.name})")
        lines.append("")
    outputs["md"].write_text("\n".join(lines), encoding="utf-8", newline="\n")
    return outputs


def _short(state: dict | None) -> str:
    if not state or not state.get("commit"):
        return "(커밋 없음)"
    return state["commit"][:10] + (" + 미커밋 변경" if state.get("dirty") else "")
