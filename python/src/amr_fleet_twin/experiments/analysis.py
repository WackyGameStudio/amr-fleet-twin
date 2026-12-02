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
    ("detours", "traffic_control.local_detours", "국지 회피", "{:.1f}"),
    ("reroutes", "traffic_control.dynamic_reroutes", "동적 재경로", "{:.1f}"),
    ("charging_s", "battery.charging_s", "충전 시간 s", "{:.1f}"),
    ("mean_soc", "battery.mean_soc", "평균 잔량", "{:.1%}"),
    ("low_battery", "battery.low_battery_events", "저전력 경보", "{:.1f}"),
    ("starvation_s", "factory.line_starvation_s", "라인 결품 s", "{:.1f}"),
    ("door_wait_s", "factory.door_wait_s", "문 대기 s", "{:.1f}"),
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
    "wait_fraction": "traffic wait fraction",
    "deadlocks": "deadlocks per run",
    "detours": "ORCA local detours",
    "reroutes": "dynamic reroutes",
    "charging_s": "total charging time (s)",
    "mean_soc": "mean battery SoC",
    "low_battery": "low-battery alarms",
    "starvation_s": "line starvation time (s)",
    "door_wait_s": "door interlock wait (s)",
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
    if isinstance(value, str) and value.endswith(".json"):
        return Path(value).stem  # layouts/w1_loop.json -> w1_loop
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
    heat_cfg = exp.get("heatmap")
    if heat_cfg:
        maps = node_wait_maps(manifest, root)
        path = result_dir / "node_wait.png"
        if heatmap_figure(maps, heat_cfg["by"], heat_cfg["values"], path, root):
            outputs["node_wait"] = path
            lines += [
                "## 노드별 대기 (병목)",
                "",
                "교통 대기 또는 보호 정지로 로봇이 서 있던 시간을, 그 로봇이 있던 노드에 쌓은 값입니다 (측정 구간 기준, 시간당 로봇·초, 시드 평균).",
                "",
                node_wait_table(maps, heat_cfg["by"], heat_cfg["values"]).rstrip(),
                "",
                f"![node_wait]({path.name})",
                "",
            ]
    outputs["md"].write_text("\n".join(lines), encoding="utf-8", newline="\n")
    return outputs


# --------------------------------------------------------------------------- bottleneck map
@dataclass
class NodeWaitMap:
    params: dict[str, Any]
    layout_path: str
    wait_per_hour: dict[str, float]  # node id -> robot-seconds waiting per measured hour, mean over seeds
    seeds: int

    @property
    def total(self) -> float:
        return sum(self.wait_per_hour.values())

    def top(self, n: int) -> list[tuple[str, float]]:
        return sorted(self.wait_per_hour.items(), key=lambda item: -item[1])[:n]


def node_wait_maps(manifest: dict, root: Path = REPO_ROOT) -> list[NodeWaitMap]:
    """Per condition: KPI `node_wait_s` (traffic hold or protective stop, measured window) as s per hour, seed mean."""
    matrix_keys = list(manifest["experiment"].get("matrix", {}))
    groups: dict[tuple, list[dict]] = {}
    for run in manifest["runs"]:
        if run.get("status") != "ok":
            continue
        groups.setdefault(tuple(run["params"].get(k) for k in matrix_keys), []).append(run)
    maps = []
    for key, runs in groups.items():
        totals: dict[str, float] = {}
        for run in runs:
            kpi = json.loads((root / run["kpi"]).read_text(encoding="utf-8"))
            scale = 3600.0 / max(float(kpi.get("measured_seconds", 3600)), 1.0)
            for node, seconds in kpi.get("node_wait_s", {}).items():
                totals[node] = totals.get(node, 0.0) + float(seconds) * scale
        scenario = json.loads((root / runs[0]["scenario"]).read_text(encoding="utf-8"))
        maps.append(NodeWaitMap(dict(zip(matrix_keys, key)), scenario["layout"],
                                {node: total / len(runs) for node, total in totals.items()}, len(runs)))
    return maps


def _select(maps: list[NodeWaitMap], by: str, value: Any) -> list[NodeWaitMap]:
    return [m for m in maps if m.params.get(by) == value]


def _others(m: NodeWaitMap, by: str) -> str:
    return ", ".join(_param_text(v) for k, v in m.params.items() if k != by)


def node_wait_table(maps: list[NodeWaitMap], by: str, values: list[Any], top: int = 4) -> str:
    lines = [f"| {by} | 조건 | 합계 s/h | 대기 상위 노드 (s/h) |", "| ---: | :--- | ---: | :--- |"]
    for value in values:
        for m in _select(maps, by, value):
            nodes = ", ".join(f"{node} {seconds:.0f}" for node, seconds in m.top(top))
            lines.append(f"| {_param_text(value)} | {_others(m, by)} | {m.total:.0f} | {nodes} |")
    return "\n".join(lines) + "\n"


def heatmap_figure(maps: list[NodeWaitMap], by: str, values: list[Any], path: Path, root: Path = REPO_ROOT,
                   px_per_m: float = 24.0, margin_m: float = 1.0) -> Path | None:
    """Grid of layout top views (rows: `by` values, columns: the other conditions), node circles sized and
    coloured by waiting time, one colour scale for the whole figure."""
    rows = [_select(maps, by, v) for v in values]
    rows = [r for r in rows if r]
    if not rows:
        return None
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import Normalize
    from PIL import Image

    from ..layout.preview import render
    from ..layout.schema import load_layout

    layouts = {m.layout_path: load_layout(root / m.layout_path, validate=False) for r in rows for m in r}
    vmax = max(max(m.wait_per_hour.values(), default=0.0) for r in rows for m in r) or 1.0
    norm = Normalize(0.0, vmax)
    cmap = plt.get_cmap("YlOrRd")
    ncols = max(len(r) for r in rows)
    sample = next(iter(layouts.values())).bounds
    aspect = (sample.sy + 2 * margin_m) / (sample.sx + 2 * margin_m)
    fig, axes = plt.subplots(len(rows), ncols, figsize=(5.4 * ncols + 1.2, 5.4 * aspect * len(rows) + 0.7), dpi=150,
                             squeeze=False, layout="constrained")
    for i, row in enumerate(rows):
        for j in range(ncols):
            ax = axes[i][j]
            ax.axis("off")
            if j >= len(row):
                continue
            m = row[j]
            layout = layouts[m.layout_path]
            b = layout.bounds
            base = render(layout, px_per_m, margin_m).convert("RGB")
            # Fade the layout so the heat marks stand out.
            base = Image.blend(base, Image.new("RGB", base.size, (255, 255, 255)), 0.55)
            ax.imshow(base)

            def px(x: float, y: float) -> tuple[float, float]:
                return (x - b.xmin + margin_m) * px_per_m, (b.ymax + margin_m - y) * px_per_m

            xs, ys, cs, ss = [], [], [], []
            for node_id, node in layout.nodes.items():
                seconds = m.wait_per_hour.get(node_id, 0.0)
                if seconds <= 0.0:
                    continue
                x, y = px(node.x, node.y)
                xs.append(x)
                ys.append(y)
                cs.append(seconds)
                ss.append(12 + 380 * seconds / vmax)
            ax.scatter(xs, ys, s=ss, c=cs, cmap=cmap, norm=norm, edgecolors="black", linewidths=0.4, alpha=0.9, zorder=3)
            ranked = [(n, s) for n, s in m.top(3) if s > 0.0 and n in layout.nodes]
            for rank, (node_id, _) in enumerate(ranked, 1):
                node = layout.nodes[node_id]
                ax.annotate(str(rank), px(node.x, node.y), xytext=(0, 0), textcoords="offset points", fontsize=7,
                            fontweight="bold", ha="center", va="center", color="white", zorder=4)
            legend = "\n".join(f"{rank}. {node_id}  {seconds:.0f} s/h" for rank, (node_id, seconds) in enumerate(ranked, 1))
            ax.text(0.985, 0.975, legend, transform=ax.transAxes, fontsize=7.5, va="top", ha="right", family="monospace",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="0.6", alpha=0.92), zorder=5)
            ax.set_title(f"{_others(m, by)}, {by.split('.')[0]} {_param_text(m.params.get(by))}: total {m.total:,.0f} s/h", fontsize=10)
    fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), ax=axes, shrink=0.8, pad=0.02,
                 label="robot-seconds waiting per hour\n(traffic hold or protective stop)")
    fig.suptitle("Where robots wait: per-node waiting time, mean over seeds", fontsize=12)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    return path


def _short(state: dict | None) -> str:
    if not state or not state.get("commit"):
        return "(커밋 없음)"
    return state["commit"][:10] + (" + 미커밋 변경" if state.get("dirty") else "")
