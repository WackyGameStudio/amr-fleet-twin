"""Parametric warehouse generator (original design, not modelled on any real site).

Plan view, x east, y north, origin at the floor centre:

    +----------------------------------------------------------------+
    |        --> north perimeter (one-way, eastbound) -->            |
    | P  ^ |=================== rack ===================| |  S  ||    |
    | D  | |   aisle 3 (single lane, pick points)       | v  S  ||    |  conveyors
    | D  | |=================== rack ===================| |  S  ||    |  on the east
    | D  | |   aisle 2 ...                               | v  S  ||    |  wall
    | P  ^ |=================== rack ===================| |           |
    |        <-- south perimeter (one-way, westbound) <--            |
    +----------------------------------------------------------------+

Travel network:

- Main aisles and perimeter aisles form one one-way ring (clockwise from above: north on the west aisle, south on
  the east aisle). A ring has no small loops, so queues on it cannot lock each other up.
- Rack aisles are single-lane corridors between the west and east sides of the ring (the traffic controller
  reserves a two-way corridor as a whole). `aisle_mode="loop"` makes them one-way with alternating directions
  (bottleneck experiment E2): robots may then follow each other through an aisle.
- Charging docks and parking spots are dead-end spurs off the west aisle, conveyor stations dead-end spurs off
  the east aisle. Spurs join the ring between rack aisles, never at an aisle junction, so a robot leaving a spur
  never waits on a robot leaving an aisle at the same junction.
- A speed-limit sector and a worker zone cover the station area. Six worker routes: a station operator crossing the
  station spurs, pickers in two rack aisles (stopping at every bay), walkways across the main and perimeter aisles.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass

from .schema import FORMAT_VERSION, LAYOUT_FORMAT


@dataclass(frozen=True)
class WarehouseParams:
    id: str = "w1_base"
    description: str = ""
    size_x: float = 40.0
    size_y: float = 28.0
    wall_height: float = 4.0
    wall_thickness: float = 0.3
    # Rack block
    n_aisles: int = 4
    aisle_width: float = 2.2
    rack_depth: float = 2.4
    rack_height: float = 3.0
    rack_x0: float = -11.0
    rack_x1: float = 7.0
    rack_bay: float = 3.0          # pick point spacing along an aisle
    aisle_mode: str = "two_way"    # "two_way" | "loop"
    # Main aisles (one-way ring) on both ends of the rack block
    main_aisle_width: float = 4.0
    # West wall: docks and parking; east wall: stations. All between rack aisle junctions.
    n_docks: int = 3
    n_park: int = 2
    n_stations: int = 4
    station_x: float = 15.5
    conveyor_depth: float = 2.5
    station_transfer_s: float = 6.0
    station_speed_limit: float = 0.6
    robot_half_width: float = 0.3
    min_node_spacing: float = 1.2

    def to_json(self) -> dict:
        return asdict(self)


def _r(value: float) -> float:
    return round(value, 4)


def generate(p: WarehouseParams) -> dict:
    hx, hy = p.size_x / 2, p.size_y / 2
    rack_rows = p.n_aisles + 1
    block_h = rack_rows * p.rack_depth + p.n_aisles * p.aisle_width
    if block_h > p.size_y - 2 * 3.0:
        raise ValueError("rack block leaves less than 3 m for each perimeter aisle")
    block_y0 = -block_h / 2
    west_x = p.rack_x0 - p.main_aisle_width / 2
    east_x = p.rack_x1 + p.main_aisle_width / 2
    perimeter_w = hy - block_h / 2
    south_y = -hy + perimeter_w / 2
    north_y = hy - perimeter_w / 2
    walls = [
        {"id": "wall_s", "center": [0.0, _r(-hy - p.wall_thickness / 2)], "size": [_r(p.size_x + 2 * p.wall_thickness), p.wall_thickness]},
        {"id": "wall_n", "center": [0.0, _r(hy + p.wall_thickness / 2)], "size": [_r(p.size_x + 2 * p.wall_thickness), p.wall_thickness]},
        {"id": "wall_w", "center": [_r(-hx - p.wall_thickness / 2), 0.0], "size": [p.wall_thickness, p.size_y]},
        {"id": "wall_e", "center": [_r(hx + p.wall_thickness / 2), 0.0], "size": [p.wall_thickness, p.size_y]},
    ]

    racks = []
    aisle_ys = []
    y = block_y0
    for row in range(rack_rows):
        racks.append(
            {
                "id": f"rack_{row}",
                "center": [_r((p.rack_x0 + p.rack_x1) / 2), _r(y + p.rack_depth / 2)],
                "size": [_r(p.rack_x1 - p.rack_x0), p.rack_depth],
                "height": p.rack_height,
            }
        )
        y += p.rack_depth
        if row < p.n_aisles:
            aisle_ys.append(_r(y + p.aisle_width / 2))
            y += p.aisle_width

    # Junctions on both main aisles: every rack aisle, the midpoints between them and one pitch beyond each end.
    # Spurs (docks, parking, stations) use the non-aisle junctions, closest to the centre first.
    pitch = (p.rack_depth + p.aisle_width) / 2
    mids = [_r((a + b) / 2) for a, b in zip(aisle_ys, aisle_ys[1:])]
    spur_slots = sorted([*mids, _r(aisle_ys[0] - pitch), _r(aisle_ys[-1] + pitch)], key=lambda v: (abs(v), v))
    junction_ys = sorted({*aisle_ys, *spur_slots})
    if junction_ys[0] - south_y < p.min_node_spacing or north_y - junction_ys[-1] < p.min_node_spacing:
        raise ValueError("outer junctions too close to the perimeter aisles")
    if p.n_docks + p.n_park > len(spur_slots):
        raise ValueError(f"at most {len(spur_slots)} docks + parking spots")
    if p.n_stations > len(spur_slots):
        raise ValueError(f"at most {len(spur_slots)} stations")
    dock_ys = sorted(spur_slots[: p.n_docks])
    park_ys = sorted(spur_slots[p.n_docks : p.n_docks + p.n_park])
    station_ys = sorted(spur_slots[: p.n_stations])

    nodes: list[dict] = []
    edges: list[dict] = []

    def node(node_id: str, x: float, y: float, kind: str = "waypoint", heading: float | None = None) -> str:
        entry = {"id": node_id, "x": _r(x), "y": _r(y), "kind": kind}
        if heading is not None:
            entry["heading_deg"] = heading
        nodes.append(entry)
        return node_id

    def edge(a: str, b: str, **attrs) -> None:
        edges.append({"a": a, "b": b, **attrs})

    def lane(chain: list[str], width: float) -> None:
        for a, b in zip(chain, chain[1:]):
            edge(a, b, oneway=True, lane="single", width=_r(width))

    # One-way ring, clockwise from above: north on the west aisle, east on the north perimeter, south on the east
    # aisle, west on the south perimeter.
    west = {v: node(f"W{k}", west_x, v) for k, v in enumerate(junction_ys)}
    east = {v: node(f"E{k}", east_x, v) for k, v in enumerate(junction_ys)}
    c_sw, c_nw = node("C_SW", west_x, south_y), node("C_NW", west_x, north_y)
    c_ne, c_se = node("C_NE", east_x, north_y), node("C_SE", east_x, south_y)
    mid_x = (west_x + east_x) / 2
    n_mid, s_mid = node("NP0", mid_x, north_y), node("SP0", mid_x, south_y)
    lane([c_sw, *[west[v] for v in junction_ys], c_nw], p.main_aisle_width)
    lane([c_nw, n_mid, c_ne], perimeter_w)
    lane([c_ne, *[east[v] for v in reversed(junction_ys)], c_se], p.main_aisle_width)
    lane([c_se, s_mid, c_sw], perimeter_w)

    # Rack aisles: single-lane corridors between the inner lanes, pick points facing the racks.
    n_bays = int((p.rack_x1 - p.rack_x0) // p.rack_bay)
    bay_x0 = p.rack_x0 + ((p.rack_x1 - p.rack_x0) - n_bays * p.rack_bay) / 2 + p.rack_bay / 2
    for index, yy in enumerate(aisle_ys):
        corridor = f"A{index}"
        chain = [west[yy]]
        for bay in range(n_bays):
            chain.append(node(f"A{index}_{bay}", bay_x0 + bay * p.rack_bay, yy, "pickup", 90.0))
        chain.append(east[yy])
        eastbound = index % 2 == 0
        for a, b in zip(chain, chain[1:]):
            attrs = {"lane": "single", "width": p.aisle_width, "corridor": corridor}
            if p.aisle_mode == "loop":
                attrs["oneway"] = True
                if not eastbound:
                    a, b = b, a
            edge(a, b, **attrs)

    # Dead-end spurs: docks and parking off the west aisle, stations off the east aisle.
    west_wall_x = -hx + 1.5
    spur = {"lane": "single", "width": 2.0}
    docks = []
    for index, yy in enumerate(dock_ys):
        dock_node = node(f"D{index}", west_wall_x, yy, "dock", 180.0)
        edge(west[yy], dock_node, **spur, corridor=f"spur_D{index}")
        docks.append({"id": f"dock_{index}", "node": dock_node})
    for index, yy in enumerate(park_ys):
        edge(west[yy], node(f"P{index}", west_wall_x, yy, "park", 180.0), **spur, corridor=f"spur_P{index}")

    stations = []
    conveyors = []
    for index, yy in enumerate(station_ys):
        station_node = node(f"S{index}", p.station_x, yy, "station", 0.0)
        edge(east[yy], station_node, **spur, speed_limit=p.station_speed_limit, corridor=f"spur_S{index}")
        stations.append({"id": f"station_{index}", "node": station_node, "transfer_s": p.station_transfer_s})
        conveyors.append(
            {
                "id": f"conveyor_{index}",
                "kind": "conveyor",
                "center": [_r(hx - p.conveyor_depth / 2), yy],
                "size": [p.conveyor_depth, 1.6],
                "height": 0.8,
            }
        )

    station_zone = [
        [_r(east_x + p.main_aisle_width / 2), _r(station_ys[0] - 2.0)],
        [_r(hx - p.conveyor_depth), _r(station_ys[0] - 2.0)],
        [_r(hx - p.conveyor_depth), _r(station_ys[-1] + 2.0)],
        [_r(east_x + p.main_aisle_width / 2), _r(station_ys[-1] + 2.0)],
    ]
    worker_x = _r((east_x + p.main_aisle_width / 2 + p.station_x) / 2)
    sectors = [
        {"id": "station_speed", "kind": "speed_limit", "speed_limit": p.station_speed_limit, "polygon": station_zone},
        {"id": "station_workers", "kind": "worker_zone", "polygon": station_zone},
        {
            "id": "maintenance",
            "kind": "forbidden",
            "polygon": [[_r(east_x + 2.5), _r(north_y - 1.0)], [_r(hx - 0.5), _r(north_y - 1.0)], [_r(hx - 0.5), _r(hy - 0.5)], [_r(east_x + 2.5), _r(hy - 0.5)]],
        },
    ]
    # Worker routes (order = order in which a scenario with N workers uses them). Workers do not yield to robots.
    def route(route_id, points, speed, pause_s, pause_at="ends"):
        return {"id": route_id, "points": [[_r(x), _r(y)] for x, y in points], "speed": speed, "pause_s": pause_s,
                "pause_at": pause_at, "loop": False}

    bay_xs = [bay_x0 + bay * p.rack_bay for bay in range(n_bays)]
    picker_offset = p.aisle_width / 2 - 0.55  # picker walks along one rack face, 0.55 m off the robot's centre line
    workers = [
        # Station operator walking along the conveyors, across every station spur.
        route("station_operator", [(worker_x, station_ys[0] - 1.5), (worker_x, station_ys[-1] + 1.5)], 1.0, 4.0),
        # Pickers in two rack aisles, stopping at every bay.
        route("picker_A1", [(x, aisle_ys[1] + picker_offset) for x in bay_xs], 0.8, 6.0, "points"),
        # Walkway across the west main aisle (between the dock / parking spurs and the rack block).
        route("crosswalk_west", [(-hx + 0.6, (junction_ys[0] + junction_ys[1]) / 2), (p.rack_x0 - 0.35, (junction_ys[0] + junction_ys[1]) / 2)], 1.2, 3.0),
        route("picker_A2", [(x, aisle_ys[2] - picker_offset) for x in bay_xs], 0.8, 6.0, "points"),
        # Walkways across the east main aisle and the south perimeter.
        route("crosswalk_east", [(p.rack_x1 + 0.35, (junction_ys[-1] + junction_ys[-2]) / 2), (east_x + p.main_aisle_width / 2 + 1.5, (junction_ys[-1] + junction_ys[-2]) / 2)], 1.2, 3.0),
        route("crosswalk_south", [((p.rack_x0 + p.rack_x1) / 2 + p.rack_bay, -hy + 0.4), ((p.rack_x0 + p.rack_x1) / 2 + p.rack_bay, block_y0 - 0.35)], 1.2, 3.0),
    ]

    return {
        "format": LAYOUT_FORMAT,
        "format_version": FORMAT_VERSION,
        "id": p.id,
        "description": p.description,
        "frame": "Right-handed, metres, x east, y north, z up (ROS REP 103), origin at the floor centre. Headings in degrees, counter-clockwise from +x.",
        "generator": "amr_fleet_twin.layout.generate",
        "params": p.to_json(),
        "bounds": {"center": [0.0, 0.0], "size": [p.size_x, p.size_y]},
        "wall_height": p.wall_height,
        "walls": walls,
        "racks": racks + conveyors,
        "nodes": nodes,
        "edges": edges,
        "stations": stations,
        "docks": docks,
        "sectors": sectors,
        "workers": workers,
    }


PRESETS = {
    "w1_base": WarehouseParams(
        id="w1_base",
        description="Original AMR Fleet Twin warehouse: one-way ring road, 4 single-lane two-way rack aisles, 4 conveyor stations, 3 charging docks, 2 parking spots.",
    ),
    "w1_loop": WarehouseParams(
        id="w1_loop",
        description="w1_base with one-way rack aisles in alternating directions (bottleneck experiment E2 candidate).",
        aisle_mode="loop",
    ),
    "w2_large": WarehouseParams(
        id="w2_large",
        description="Large warehouse for scale and performance tests (P1): 80 x 50 m, 8 one-way rack aisles in alternating directions, 8 stations, 5 docks, 4 parking spots.",
        size_x=80.0,
        size_y=50.0,
        n_aisles=8,
        rack_x0=-31.0,
        rack_x1=27.0,
        aisle_mode="loop",
        n_docks=5,
        n_park=4,
        n_stations=8,
        station_x=35.5,
    ),
}


def dumps(layout: dict) -> str:
    """Stable text form (LF, 2-space indent) so the file hash only changes when the content does."""
    return json.dumps(layout, indent=2, ensure_ascii=False) + "\n"
