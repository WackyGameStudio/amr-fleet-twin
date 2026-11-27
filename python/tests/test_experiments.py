import copy
import json

import pytest

from amr_fleet_twin.experiments import ExperimentError, load_experiment, parse_experiment, report, summarize
from amr_fleet_twin.experiments.analysis import node_wait_maps, node_wait_table
from amr_fleet_twin.experiments.runner import git_state, split_batches
from amr_fleet_twin.experiments.spec import get_dotted, run_id, set_dotted
from amr_fleet_twin.paths import REPO_ROOT

BASE = {
    "format": "amrtwin-scenario",
    "format_version": 1,
    "id": "base",
    "layout": "layouts/w1_base.json",
    "robots": 4,
    "traffic": {"enabled": True},
    "demand": {"mode": "saturate", "queue": 0},
}
SPEC = {
    "format": "amrtwin-experiment",
    "format_version": 1,
    "id": "ex",
    "base": "scenarios/base.json",
    "overrides": {"duration_s": 600, "safety.mode": "fixed_large"},
    "matrix": {"robots": [2, 8], "traffic.enabled": [False, True]},
    "seeds": [1, 2, 3],
    "plot": {"x": "robots", "series": "traffic.enabled"},
}


def make(spec=SPEC, base=BASE):
    return parse_experiment(copy.deepcopy(spec), copy.deepcopy(base), REPO_ROOT / "scenarios" / "base.json")


def test_expansion_covers_matrix_and_seeds():
    runs = make().runs()
    assert len(runs) == 2 * 2 * 3
    assert len({r.run_id for r in runs}) == len(runs)
    first = runs[0]
    assert first.params == {"robots": 2, "traffic.enabled": False} and first.seed == 1
    assert first.run_id == "robots-2__traffic_enabled-off__seed-1"
    s = first.scenario
    assert s["robots"] == 2 and s["traffic"]["enabled"] is False and s["seed"] == 1
    assert s["duration_s"] == 600 and s["safety"]["mode"] == "fixed_large"  # override creates the object
    assert s["id"] == "ex__robots-2__traffic_enabled-off__seed-1"
    assert BASE["traffic"]["enabled"] is True  # base untouched
    # Runs of one condition differ only by seed.
    assert len({r.condition for r in runs}) == 4


def test_dotted_helpers():
    data = {"a": {"b": 1}}
    set_dotted(data, "a.c.d", 2)
    assert get_dotted(data, "a.c.d") == 2 and get_dotted(data, "a.x", "-") == "-"
    with pytest.raises(ExperimentError):
        set_dotted({"a": 3}, "a.b", 1)
    assert run_id({"layout": "layouts/w1_loop.json"}, 2) == "layout-layouts_w1_loop__seed-2"


def test_spec_errors():
    with pytest.raises(ExperimentError, match="format"):
        make({**SPEC, "format_version": 9})
    with pytest.raises(ExperimentError, match="seeds"):
        make({**SPEC, "seeds": [1, 1]})
    with pytest.raises(ExperimentError, match="matrix"):
        make({**SPEC, "matrix": {"robots": []}})
    with pytest.raises(ExperimentError, match="base"):
        make(SPEC, {**BASE, "format": "other"})


def test_batches_balance_robot_counts():
    runs = make().runs()
    batches = split_batches(runs, 3)
    assert sorted(r.run_id for b in batches for r in b) == sorted(r.run_id for r in runs)
    loads = [sum(r.scenario["robots"] for r in b) for b in batches]
    assert max(loads) - min(loads) <= 8


def test_committed_specs_expand():
    experiment = load_experiment(REPO_ROOT / "experiments" / "e1.json")
    runs = experiment.runs()
    assert len(runs) == 5 * 2 * 3
    assert all(r.scenario["format"] == "amrtwin-scenario" and r.scenario["layout"] == "layouts/w1_base.json" for r in runs)
    e2 = load_experiment(REPO_ROOT / "experiments" / "e2.json").runs()
    assert {r.scenario["layout"] for r in e2} == {"layouts/w1_base.json", "layouts/w1_loop.json"}
    assert all((REPO_ROOT / r.scenario["layout"]).is_file() and r.scenario["traffic"]["enabled"] for r in e2)


def test_node_wait_map_and_figure(tmp_path):
    """Bottleneck map: seed mean of node_wait_s scaled to s per measured hour, table and figure per condition."""
    spec = {**SPEC, "matrix": {"layout": ["layouts/w1_base.json", "layouts/w1_loop.json"], "robots": [8]},
            "heatmap": {"by": "robots", "values": [8]}}
    experiment = make(spec)
    (tmp_path / "kpi").mkdir()
    (tmp_path / "scenarios").mkdir()
    (tmp_path / "layouts").mkdir()
    for name in ("w1_base", "w1_loop"):
        (tmp_path / "layouts" / f"{name}.json").write_bytes((REPO_ROOT / "layouts" / f"{name}.json").read_bytes())
    manifest_runs = []
    for run in experiment.runs():
        wait = {"E5": 100.0 * run.seed, "W0": 50.0} if run.params["layout"].endswith("w1_base.json") else {"A2_5": 30.0}
        kpi = {"measured_seconds": 1800, "node_wait_s": wait, "orders": {"throughput_per_hour": 1.0}}
        (tmp_path / "kpi" / f"{run.run_id}.json").write_text(json.dumps(kpi), encoding="utf-8")
        (tmp_path / "scenarios" / f"{run.run_id}.json").write_text(json.dumps(run.scenario), encoding="utf-8")
        manifest_runs.append({"run_id": run.run_id, "params": run.params, "seed": run.seed, "status": "ok",
                              "kpi": f"kpi/{run.run_id}.json", "scenario": f"scenarios/{run.run_id}.json"})
    manifest = {"experiment": experiment.raw, "base_scenario": "scenarios/base.json", "runs": manifest_runs,
                "engine": {}, "git": {}, "inputs": {}, "batches": [{}], "wall_s": 1.0}
    maps = {m.params["layout"]: m for m in node_wait_maps(manifest, tmp_path)}
    base = maps["layouts/w1_base.json"]
    assert base.seeds == 3
    assert base.wait_per_hour["E5"] == pytest.approx(400.0)  # mean(100, 200, 300) s per 1800 s -> per hour
    assert base.top(1) == [("E5", pytest.approx(400.0))] and base.total == pytest.approx(500.0)
    assert "| 8 | w1_loop | 60 | A2_5 60 |" in node_wait_table(list(maps.values()), "robots", [8])

    (tmp_path / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    outputs = report(tmp_path, tmp_path)
    assert outputs["node_wait"].is_file()
    assert "| 8 | w1_base | 500 | E5 400, W0 100 |" in outputs["md"].read_text(encoding="utf-8")


def test_git_state_outside_a_repository(tmp_path):
    assert git_state(tmp_path)["commit"] is None


def test_summary_statistics_and_report(tmp_path):
    experiment = make()
    runs = experiment.runs()
    (tmp_path / "kpi").mkdir()
    manifest_runs = []
    for index, run in enumerate(runs):
        throughput = 10.0 * run.params["robots"] + (5.0 if run.params["traffic.enabled"] else 0.0) + run.seed
        kpi = {
            "orders": {"throughput_per_hour": throughput, "throughput_per_robot_hour": throughput / run.params["robots"], "mean_cycle_s": 100},
            "productive_fraction": 0.5,
            "traffic_control": {"wait_fraction": 0.1, "deadlocks": 0, "collisions": 0},
            "safety": {"protective_stops_per_hour": 2, "interventions_per_hour": 0, "min_center_distance_m": 1.1},
            "trajectory_hash": f"h{index}",
        }
        path = tmp_path / "kpi" / f"{run.run_id}.json"
        path.write_text(json.dumps(kpi), encoding="utf-8")
        failed = run.run_id.endswith("seed-3") and run.params == {"robots": 8, "traffic.enabled": True}
        manifest_runs.append({"run_id": run.run_id, "params": run.params, "seed": run.seed,
                              "kpi": f"kpi/{run.run_id}.json", "status": "failed" if failed else "ok"})
    manifest = {
        "experiment": experiment.raw, "base_scenario": "scenarios/base.json", "runs": manifest_runs,
        "engine": {"version": "5.8.0"}, "git": {}, "inputs": {}, "batches": [{}], "wall_s": 1.0,
    }
    conditions = summarize(manifest, tmp_path)
    assert [c.params for c in conditions] == [
        {"robots": 2, "traffic.enabled": False}, {"robots": 2, "traffic.enabled": True},
        {"robots": 8, "traffic.enabled": False}, {"robots": 8, "traffic.enabled": True},
    ]
    first = conditions[0].stats["throughput"]
    assert first.n == 3 and first.mean == pytest.approx(22.0) and first.std == pytest.approx(1.0)
    assert conditions[3].stats["throughput"].n == 2  # failed run skipped

    (tmp_path / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    outputs = report(tmp_path, tmp_path)
    text = outputs["md"].read_text(encoding="utf-8")
    assert "| 2 | off | 22.0 ± 1.0 |" in text
    csv_lines = outputs["csv"].read_text(encoding="utf-8").splitlines()
    assert csv_lines[0].startswith("robots,traffic.enabled,seeds,throughput_mean,throughput_std")
    assert len(csv_lines) == 5
    assert outputs["throughput"].is_file()
