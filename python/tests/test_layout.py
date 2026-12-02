import copy
import json

import pytest

from amr_fleet_twin.layout import PRESETS, LayoutFormatError, dumps, generate, load_layout, parse_layout, validate_layout
from amr_fleet_twin.layout.schema import reachable
from amr_fleet_twin.paths import LAYOUTS_DIR


# Expected counts per preset: (pickups, stations, docks)
PRESET_COUNTS = {
    "w1_base": (24, 4, 3),
    "w1_loop": (24, 4, 3),
    "w2_large": (152, 8, 5),
    "f1_factory_warehouse": (12, 7, 7),
}


@pytest.mark.parametrize("name", sorted(PRESETS))
def test_presets_are_valid(name):
    layout = parse_layout(generate(PRESETS[name]))
    assert validate_layout(layout) == []
    pickups, stations, docks = PRESET_COUNTS[name]
    assert len(layout.nodes_of_kind("pickup")) == pickups
    assert len(layout.stations) == stations and len(layout.docks) == docks


@pytest.mark.parametrize("name", sorted(PRESETS))
def test_committed_layouts_match_generator(name):
    """layouts/*.json are generated files: regenerate with `python -m amr_fleet_twin.layout gen` after changes."""
    path = LAYOUTS_DIR / f"{name}.json"
    assert path.read_text(encoding="utf-8") == dumps(generate(PRESETS[name]))
    load_layout(path)


def test_generation_is_deterministic():
    assert dumps(generate(PRESETS["w1_base"])) == dumps(generate(PRESETS["w1_base"]))


def test_corridors_and_ring():
    layout = parse_layout(generate(PRESETS["w1_base"]))
    corridors = {}
    for edge in layout.edges:
        if edge.corridor:
            assert edge.lane == "single" and not edge.oneway
            corridors.setdefault(edge.corridor, []).append(edge)
        else:
            assert edge.oneway, f"{edge.a}-{edge.b}: every edge outside a corridor is part of the one-way ring"
    assert all(len(corridors[f"A{i}"]) == 7 for i in range(4))  # 6 pick points + 2 ring junctions
    spurs = [c for c in corridors if c.startswith("spur_")]
    assert len(spurs) == 4 + 3 + 2 and all(len(corridors[c]) == 1 for c in spurs)
    # Spurs never share a ring junction with a rack aisle.
    aisle_ends = {n for c, edges in corridors.items() if c.startswith("A") for e in edges for n in (e.a, e.b) if n[0] in "WE"}
    spur_ends = {n for c in spurs for e in corridors[c] for n in (e.a, e.b) if n[0] in "WE"}
    assert aisle_ends and spur_ends and not aisle_ends & spur_ends


def test_ring_is_clockwise():
    layout = parse_layout(generate(PRESETS["w1_base"]))
    ring = [e for e in layout.edges if e.oneway]
    north = [e for e in ring if e.a.startswith("W") and e.b.startswith("W")]
    south = [e for e in ring if e.a.startswith("E") and e.b.startswith("E")]
    assert len(north) == len(south) == 8
    assert all(layout.nodes[e.b].y > layout.nodes[e.a].y for e in north)
    assert all(layout.nodes[e.b].y < layout.nodes[e.a].y for e in south)


def test_validation_rejects_crossing_edges_and_close_nodes():
    data = generate(PRESETS["w1_base"])
    crossing = copy.deepcopy(data)
    crossing["edges"].append({"a": "P0", "b": "W3", "lane": "single"})  # diagonal over the dock spur W2-D0
    assert any("cross without a shared node" in p for p in validate_layout(parse_layout(crossing)))
    close = copy.deepcopy(data)
    close["nodes"].append({"id": "near", "x": data["nodes"][0]["x"] + 0.5, "y": data["nodes"][0]["y"]})
    close["edges"].append({"a": "near", "b": data["nodes"][0]["id"], "lane": "single"})
    assert any("closer than" in p for p in validate_layout(parse_layout(close)))


def test_loop_variant_alternates_one_way_aisles():
    layout = parse_layout(generate(PRESETS["w1_loop"]))
    for index in range(4):
        edges = [e for e in layout.edges if e.corridor == f"A{index}"]
        assert all(e.oneway for e in edges)
        dx = [layout.nodes[e.b].x - layout.nodes[e.a].x for e in edges]
        assert all(d > 0 for d in dx) if index % 2 == 0 else all(d < 0 for d in dx)
    # One-way aisles still leave every node reachable from every node.
    adjacency = layout.adjacency()
    assert all(reachable(adjacency, node) == set(layout.nodes) for node in ("D0", "S3", "A1_0", "A2_5"))


def test_validation_reports_problems():
    data = generate(PRESETS["w1_base"])

    inside_rack = copy.deepcopy(data)
    rack = inside_rack["racks"][0]
    inside_rack["nodes"].append({"id": "bad", "x": rack["center"][0], "y": rack["center"][1]})
    inside_rack["edges"].append({"a": "bad", "b": "W0"})
    problems = validate_layout(parse_layout(inside_rack))
    assert any("node bad inside rack" in p for p in problems)
    assert any("edge bad-W0 crosses rack" in p for p in problems)

    stranded = copy.deepcopy(data)
    for edge in stranded["edges"]:
        if edge["b"] == "S0":
            edge["oneway"] = True  # S0 can be entered but never left
    assert any("not strongly connected" in p for p in validate_layout(parse_layout(stranded)))


def test_format_errors():
    data = generate(PRESETS["w1_base"])
    with pytest.raises(LayoutFormatError, match="unknown node"):
        broken = copy.deepcopy(data)
        broken["edges"][0]["b"] = "nowhere"
        parse_layout(broken)
    with pytest.raises(LayoutFormatError, match="duplicate"):
        broken = copy.deepcopy(data)
        broken["nodes"].append(dict(broken["nodes"][0]))
        parse_layout(broken)
    with pytest.raises(LayoutFormatError, match="format"):
        parse_layout({**data, "format_version": 99})


def test_sectors_cover_the_stations():
    layout = parse_layout(generate(PRESETS["w1_base"]))
    speed = next(s for s in layout.sectors if s.kind == "speed_limit")
    for station in layout.stations:
        node = layout.nodes[station.node]
        assert speed.contains(node.x, node.y)
    assert not speed.contains(0.0, 0.0)


def test_layout_json_is_lf_and_parseable():
    raw = (LAYOUTS_DIR / "w1_base.json").read_bytes()
    assert b"\r\n" not in raw
    assert json.loads(raw)["format"] == "amrtwin-layout"
