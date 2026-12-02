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
class FactoryWarehouseParams:
    id: str = "f1_factory_warehouse"
    description: str = ""
    size_x: float = 80.0
    size_y: float = 50.0
    wall_height: float = 4.0
    wall_thickness: float = 0.3
    robot_half_width: float = 0.42
    min_node_spacing: float = 1.5

    def to_json(self) -> dict:
        return asdict(self)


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


def generate_factory_warehouse(p: FactoryWarehouseParams) -> dict:
    """Smart Factory + Logistics Warehouse composite site (80 x 50 m):
    - West (x in [-40, -11.5]): High-density rack aisles (narrow corridors) + Receiving/Shipping docks.
    - Center (x in [-11.5, +12.0]): Open multi-lane free-space plaza, scheduled temp pallets, charging bay.
    - Partition wall (x = 12.0) with 2 automatic airlock/fast doors at y = +9.5 and y = -9.5.
    - East (x in [12.0, +40.0]): Smart factory CNC, Assembly, QC, Packing cells + wide factory spine.
    """
    hx, hy = p.size_x / 2, p.size_y / 2
    walls = [
        {"id": "wall_s", "center": [0.0, _r(-hy - p.wall_thickness / 2)], "size": [_r(p.size_x + 2 * p.wall_thickness), p.wall_thickness]},
        {"id": "wall_n", "center": [0.0, _r(hy + p.wall_thickness / 2)], "size": [_r(p.size_x + 2 * p.wall_thickness), p.wall_thickness]},
        {"id": "wall_w", "center": [_r(-hx - p.wall_thickness / 2), 0.0], "size": [p.wall_thickness, p.size_y]},
        {"id": "wall_e", "center": [_r(hx + p.wall_thickness / 2), 0.0], "size": [p.wall_thickness, p.size_y]},
        # Partition wall between central plaza and factory floor with automatic door openings at y = +-9.5
        {"id": "part_wall_n", "center": [12.0, 18.25], "size": [0.4, 13.5]},
        {"id": "part_wall_m", "center": [12.0, 0.0], "size": [0.4, 15.0]},
        {"id": "part_wall_s", "center": [12.0, -18.25], "size": [0.4, 13.5]},
    ]

    racks = []
    # Warehouse racks: 5 rows at y = -12, -7, -2, +3, +8 -> 4 aisles A1 (-9.5), A2 (-4.5), A3 (+0.5), A4 (+5.5)
    aisle_ys = [-9.5, -4.5, 0.5, 5.5]
    for r_idx, ry in enumerate([-12.0, -7.0, -2.0, 3.0, 8.0]):
        racks.append({"id": f"wh_rack_{r_idx}", "kind": "rack", "center": [-22.0, ry], "size": [16.0, 2.2], "height": 3.0})

    # Factory production machines, packing conveyor, and charging bollards
    # Placed inside blocks between vertical avenues (x = 16.0, 25.2, 34.5) at x = 20.6 and x = 29.8
    racks.extend([
        {"id": "machine_cnc_1", "kind": "machine", "center": [20.6, 15.8], "size": [3.6, 2.6], "height": 2.2},
        {"id": "machine_cnc_2", "kind": "machine", "center": [29.8, 15.8], "size": [3.6, 2.6], "height": 2.2},
        {"id": "machine_asm_1", "kind": "machine", "center": [20.6, 6.4], "size": [3.6, 2.4], "height": 1.9},
        {"id": "machine_asm_2", "kind": "machine", "center": [29.8, 6.4], "size": [3.6, 2.4], "height": 1.9},
        {"id": "machine_asm_3", "kind": "machine", "center": [20.6, -3.4], "size": [3.6, 2.4], "height": 1.9},
        {"id": "machine_qc_1", "kind": "machine", "center": [29.8, -3.4], "size": [3.6, 2.4], "height": 2.0},
        {"id": "pack_conv_1", "kind": "conveyor", "center": [38.8, -4.5], "size": [2.2, 4.2], "height": 1.1},
    ])
    charger_xs = [-7.0, -2.5, 2.5, 7.0]
    for idx, cx in enumerate(charger_xs, 1):
        racks.append({"id": f"charger_box_{idx}", "kind": "charger", "center": [cx, -24.1], "size": [1.4, 0.9], "height": 1.3})

    nodes = []
    edges = []

    def add_node(nid: str, x: float, y: float, kind: str = "waypoint", heading_deg: float | None = None):
        item: dict = {"id": nid, "x": _r(x), "y": _r(y), "kind": kind}
        if heading_deg is not None:
            item["heading_deg"] = heading_deg
        nodes.append(item)

    def add_edge(a: str, b: str, oneway: bool = False, lane: str = "double", width: float = 3.2,
                 speed_limit: float | None = None, corridor: str | None = None, tol: float = 0.0):
        item: dict = {"a": a, "b": b, "oneway": oneway, "lane": lane, "width": width}
        if speed_limit is not None:
            item["speed_limit"] = speed_limit
        if corridor:
            item["corridor"] = corridor
        if tol > 0.0:
            item["corridor_tolerance"] = tol
        edges.append(item)

    # --- Warehouse spines (x = -33.5 west ring, x = -11.5 plaza west edge) ---
    # Notice row Y grid: 19.0, 14.0 (REC_1 join), 9.5 (A4_E/door line), 5.5 (A4), 0.5 (A3 & SHIP_1), -4.5 (A2), -9.5 (A1 & door line), -14.0 (SHIP_2), -19.0
    wh_rows_west = [19.0, 14.0, 5.5, 0.5, -4.5, -9.5, -14.0, -19.0]
    for y in wh_rows_west:
        add_node(f"WH_W_{int(round(y*10))}", -33.5, y)
    for a, b in zip(wh_rows_west, wh_rows_west[1:]):
        # West spine goes northbound cleanly, and bidirectional link on wide warehouse end
        add_edge(f"WH_W_{int(round(b*10))}", f"WH_W_{int(round(a*10))}", oneway=True, width=4.0, tol=0.8)

    # West Receiving / Shipping Docks
    add_node("REC_1", -37.2, 14.0, "dock", 180.0)
    add_edge("WH_W_140", "REC_1", lane="single", corridor="SPUR_REC1")
    add_node("SHIP_1", -37.2, 0.5, "dock", 180.0)
    add_edge("WH_W_5", "SHIP_1", lane="single", corridor="SPUR_SHIP1")
    add_node("SHIP_2", -37.2, -14.0, "dock", 180.0)
    add_edge("WH_W_-140", "SHIP_2", lane="single", corridor="SPUR_SHIP2")

    # Central Plaza Grid Columns: x = -11.5 (W edge), x = 0.0 (Center), x = 8.5 (E door staging)
    # Plaza Y levels: 19.0, 9.5, 5.5, 0.5, -4.5, -9.5, -19.0
    plaza_ys_w = [19.0, 9.5, 5.5, 0.5, -4.5, -9.5, -19.0]
    for y in plaza_ys_w:
        add_node(f"PLZ_W_{int(round(y*10))}", -11.5, y)
    # Connect Warehouse West to Plaza West at top (y=19) and bottom (y=-19) perimeters (free of rack aisles!)
    add_edge("WH_W_190", "PLZ_W_190", oneway=True, width=4.0, tol=1.2)
    add_edge("PLZ_W_-190", "WH_W_-190", oneway=True, width=4.0, tol=1.2)

    # Plaza East Side vertical spine at x = -11.5 (bidirectional with generous tolerance)
    for a, b in zip(plaza_ys_w, plaza_ys_w[1:]):
        add_edge(f"PLZ_W_{int(round(a*10))}", f"PLZ_W_{int(round(b*10))}", width=4.2, tol=2.2)

    # Warehouse 4 narrow rack aisles (A1=-9.5, A2=-4.5, A3=0.5, A4=5.5) connecting WH_W_* <-> PLZ_W_*
    # Wait: make WH_W connect directly into aisle mouth! Add PLZ_W only at aisle mouths + 19, 9.5, -19
    aisle_specs = [("A1", -9.5, "WH_W_-95", "PLZ_W_-95"), ("A2", -4.5, "WH_W_-45", "PLZ_W_-45"),
                   ("A3", 0.5, "WH_W_5", "PLZ_W_5"), ("A4", 5.5, "WH_W_55", "PLZ_W_55")]
    bay_xs = [-26.5, -22.0, -17.5]
    for aid, ay, w_node, e_node in aisle_specs:
        prev = w_node
        for bi, bx in enumerate(bay_xs):
            nid = f"{aid}_{bi}"
            add_node(nid, bx, ay, "pickup")
            add_edge(prev, nid, lane="single", width=2.2, corridor=aid, tol=0.0)
            prev = nid
        add_edge(prev, e_node, lane="single", width=2.2, corridor=aid, tol=0.0)

    # Central Plaza Interior Grid: x = 0.0 (Center), x = 8.5 (Door Staging) on Y = [19.0, 9.5, 0.5, -9.5, -19.0]
    core_ys = [19.0, 9.5, 0.5, -9.5, -19.0]
    for y in core_ys:
        add_node(f"PLZ_C_{int(round(y*10))}", 0.0, y)
        add_node(f"PLZ_E_{int(round(y*10))}", 8.5, y)
    for a, b in zip(core_ys, core_ys[1:]):
        add_edge(f"PLZ_C_{int(round(a*10))}", f"PLZ_C_{int(round(b*10))}", width=5.0, tol=3.0)
        add_edge(f"PLZ_E_{int(round(a*10))}", f"PLZ_E_{int(round(b*10))}", width=4.5, tol=2.5)
    for y in core_ys:
        tag = int(round(y * 10))
        add_edge(f"PLZ_W_{tag}", f"PLZ_C_{tag}", width=5.0, tol=3.0)
        add_edge(f"PLZ_C_{tag}", f"PLZ_E_{tag}", width=5.0, tol=3.0)

    # South Charging Bay spurs along y = -19.0 -> -22.5 (4 Chargers)
    for idx, cx in enumerate(charger_xs, 1):
        junction = f"PLZ_CHG_J{idx}"
        dock = f"CHG_{idx}"
        add_node(junction, cx, -19.0)
        add_node(dock, cx, -22.2, "dock", -90.0)
        add_edge(junction, dock, lane="single", width=2.8, corridor=f"SPUR_CHG{idx}")
    # Stitch south perimeter edge PLZ_W_-190 -- J1(-7) -- J2(-2.5) -- C(0) -- J3(2.5) -- J4(7.0) -- PLZ_E_-190
    # Wait: remove direct PLZ_W_-190 -- PLZ_C_-190 -- PLZ_E_-190 and insert charger junctions cleanly!
    edges = [e for e in edges if not ({e["a"], e["b"]} in ({"PLZ_W_-190", "PLZ_C_-190"}, {"PLZ_C_-190", "PLZ_E_-190"}))]
    add_edge("PLZ_W_-190", "PLZ_CHG_J1", width=4.2, tol=1.5)
    add_edge("PLZ_CHG_J1", "PLZ_CHG_J2", width=4.2, tol=1.5)
    add_edge("PLZ_CHG_J2", "PLZ_C_-190", width=4.2, tol=1.5)
    add_edge("PLZ_C_-190", "PLZ_CHG_J3", width=4.2, tol=1.5)
    add_edge("PLZ_CHG_J3", "PLZ_CHG_J4", width=4.2, tol=1.5)
    add_edge("PLZ_CHG_J4", "PLZ_E_-190", width=4.2, tol=1.5)

    # North Park Bays along y = +19.0 -> +22.2
    park_xs = [-6.0, 0.0, 6.0]
    for idx, px_val in enumerate(park_xs, 1):
        pnode = f"PARK_{idx}"
        if px_val == 0.0:
            add_node(pnode, 0.0, 22.2, "park", 90.0)
            add_edge("PLZ_C_190", pnode, lane="single", width=2.8, corridor=f"SPUR_PARK{idx}")
        else:
            junc = f"PLZ_PK_J{idx}"
            add_node(junc, px_val, 19.0)
            add_node(pnode, px_val, 22.2, "park", 90.0)
            add_edge(junc, pnode, lane="single", width=2.8, corridor=f"SPUR_PARK{idx}")
    edges = [e for e in edges if not ({e["a"], e["b"]} in ({"PLZ_W_190", "PLZ_C_190"}, {"PLZ_C_190", "PLZ_E_190"}))]
    add_edge("PLZ_W_190", "PLZ_PK_J1", width=4.2, tol=1.5)
    add_edge("PLZ_PK_J1", "PLZ_C_190", width=4.2, tol=1.5)
    add_edge("PLZ_C_190", "PLZ_PK_J3", width=4.2, tol=1.5)
    add_edge("PLZ_PK_J3", "PLZ_E_190", width=4.2, tol=1.5)

    # --- Factory Floor (East, x in [12.0, 38.0]) ---
    # Vertical avenues: x = 16.0 (Spine), x = 25.2 (Center Ave), x = 34.5 (East Spine) -> never cross machines at x = 20.6, 29.8
    fac_xs = [16.0, 25.2, 34.5]
    fac_ys = [19.0, 9.5, 0.5, -9.5, -19.0]
    for xi, fx in enumerate(fac_xs):
        for yi, fy in enumerate(fac_ys):
            add_node(f"FAC_{xi}_{yi}", fx, fy)

    # Vertical edges along x = 16.0, 25.2, 34.5 (zero machines along these columns!)
    for xi in range(len(fac_xs)):
        tol = 1.4 if xi in (0, 2) else 1.2
        for yi in range(len(fac_ys) - 1):
            if xi == 2 and fac_ys[yi] == 0.5 and fac_ys[yi + 1] == -9.5:
                add_node("FAC_PACK_J", 34.5, -4.5)
                add_edge(f"FAC_{xi}_{yi}", "FAC_PACK_J", width=4.0, tol=tol)
                add_edge("FAC_PACK_J", f"FAC_{xi}_{yi+1}", width=4.0, tol=tol)
            else:
                add_edge(f"FAC_{xi}_{yi}", f"FAC_{xi}_{yi+1}", width=4.0, tol=tol)

    # Horizontal rows y = 19.0 and y = -19.0 connect FAC_0 -- FAC_1 -- FAC_2 directly
    for yi in (0, 4):
        add_edge(f"FAC_0_{yi}", f"FAC_1_{yi}", width=4.0, tol=1.2)
        add_edge(f"FAC_1_{yi}", f"FAC_2_{yi}", width=4.0, tol=1.2)

    # Horizontal rows y = 9.5 (yi=1), 0.5 (yi=2), -9.5 (yi=3) include dedicated T-junctions at x=20.6 and x=29.8 for each cell spur
    for yi, fy in ((1, 9.5), (2, 0.5), (3, -9.5)):
        jl = f"FAC_JL_{yi}"
        jr = f"FAC_JR_{yi}"
        add_node(jl, 20.6, fy)
        add_node(jr, 29.8, fy)
        add_edge(f"FAC_0_{yi}", jl, width=4.0, tol=1.2)
        add_edge(jl, f"FAC_1_{yi}", width=4.0, tol=1.2)
        add_edge(f"FAC_1_{yi}", jr, width=4.0, tol=1.2)
        add_edge(jr, f"FAC_2_{yi}", width=4.0, tol=1.2)

    # Connect Plaza <-> Factory through 2 Automatic Door Corridors at y = +9.5 and y = -9.5
    add_node("DOOR_N_NODE", 12.0, 9.5)
    add_node("DOOR_S_NODE", 12.0, -9.5)
    add_edge("PLZ_E_95", "DOOR_N_NODE", lane="single", width=3.4, speed_limit=0.8, corridor="DOOR_N", tol=0.0)
    add_edge("DOOR_N_NODE", "FAC_0_1", lane="single", width=3.4, speed_limit=0.8, corridor="DOOR_N", tol=0.0)
    add_edge("PLZ_E_-95", "DOOR_S_NODE", lane="single", width=3.4, speed_limit=0.8, corridor="DOOR_S", tol=0.0)
    add_edge("DOOR_S_NODE", "FAC_0_3", lane="single", width=3.4, speed_limit=0.8, corridor="DOOR_S", tol=0.0)

    # Production Cell Stations (spurs off T-junctions at x = 20.6 and x = 29.8)
    add_node("CNC1_STN", 20.6, 12.8, "station", 90.0)
    add_edge("FAC_JL_1", "CNC1_STN", lane="single", corridor="SPUR_CNC1")
    add_node("CNC2_STN", 29.8, 12.8, "station", 90.0)
    add_edge("FAC_JR_1", "CNC2_STN", lane="single", corridor="SPUR_CNC2")

    add_node("ASM1_STN", 20.6, 3.6, "station", 90.0)
    add_edge("FAC_JL_2", "ASM1_STN", lane="single", corridor="SPUR_ASM1")
    add_node("ASM2_STN", 29.8, 3.6, "station", 90.0)
    add_edge("FAC_JR_2", "ASM2_STN", lane="single", corridor="SPUR_ASM2")

    add_node("ASM3_STN", 20.6, -6.2, "station", 90.0)
    add_edge("FAC_JL_3", "ASM3_STN", lane="single", corridor="SPUR_ASM3")
    add_node("QC1_STN", 29.8, -6.2, "station", 90.0)
    add_edge("FAC_JR_3", "QC1_STN", lane="single", corridor="SPUR_QC1")

    add_node("PACK1_STN", 36.8, -4.5, "station", 0.0)
    add_edge("FAC_PACK_J", "PACK1_STN", lane="single", corridor="SPUR_PACK1")

    stations = [
        {"id": "CNC_1", "node": "CNC1_STN", "transfer_s": 5.0},
        {"id": "CNC_2", "node": "CNC2_STN", "transfer_s": 5.0},
        {"id": "ASM_1", "node": "ASM1_STN", "transfer_s": 5.0},
        {"id": "ASM_2", "node": "ASM2_STN", "transfer_s": 5.0},
        {"id": "ASM_3", "node": "ASM3_STN", "transfer_s": 5.0},
        {"id": "QC_1", "node": "QC1_STN", "transfer_s": 4.0},
        {"id": "PACK_1", "node": "PACK1_STN", "transfer_s": 6.0},
    ]
    docks = [
        {"id": "REC_1", "node": "REC_1"},
        {"id": "SHIP_1", "node": "SHIP_1"},
        {"id": "SHIP_2", "node": "SHIP_2"},
        {"id": "CHG_1", "node": "CHG_1"},
        {"id": "CHG_2", "node": "CHG_2"},
        {"id": "CHG_3", "node": "CHG_3"},
        {"id": "CHG_4", "node": "CHG_4"},
    ]

    sectors = [
        {"id": "zone_warehouse", "kind": "warehouse_zone", "polygon": [[-39.5, -24.5], [-12.5, -24.5], [-12.5, 24.5], [-39.5, 24.5]]},
        {"id": "plaza_freespace", "kind": "free_space", "polygon": [[-12.2, -16.5], [10.8, -16.5], [10.8, 17.5], [-12.2, 17.5]]},
        {"id": "zone_charging", "kind": "charging_zone", "polygon": [[-10.0, -24.6], [10.0, -24.6], [10.0, -20.2], [-10.0, -20.2]]},
        {"id": "zone_factory", "kind": "factory_zone", "polygon": [[12.6, -24.5], [39.5, -24.5], [39.5, 24.5], [12.6, 24.5]]},
        {"id": "factory_speed", "kind": "speed_limit", "speed_limit": 0.9, "polygon": [[18.0, -10.5], [37.5, -10.5], [37.5, 16.5], [18.0, 16.5]]},
    ]

    doors = [
        {"id": "DOOR_N", "node": "DOOR_N_NODE", "center": [12.0, 9.5], "size": [0.35, 3.6], "open_s": 1.2, "hold_s": 3.5},
        {"id": "DOOR_S", "node": "DOOR_S_NODE", "center": [12.0, -9.5], "size": [0.35, 3.6], "open_s": 1.2, "hold_s": 3.5},
    ]

    cells = [
        {"id": "CNC_1", "kind": "machining", "input_node": "CNC1_STN", "output_node": "CNC1_STN", "buffer_capacity": 6, "initial_buffer": 4, "consume_period_s": 55.0, "low_threshold": 2},
        {"id": "CNC_2", "kind": "machining", "input_node": "CNC2_STN", "output_node": "CNC2_STN", "buffer_capacity": 6, "initial_buffer": 4, "consume_period_s": 60.0, "low_threshold": 2},
        {"id": "ASM_1", "kind": "assembly", "input_node": "ASM1_STN", "output_node": "ASM1_STN", "buffer_capacity": 6, "initial_buffer": 3, "consume_period_s": 45.0, "low_threshold": 2},
        {"id": "ASM_2", "kind": "assembly", "input_node": "ASM2_STN", "output_node": "ASM2_STN", "buffer_capacity": 6, "initial_buffer": 4, "consume_period_s": 50.0, "low_threshold": 2},
        {"id": "ASM_3", "kind": "assembly", "input_node": "ASM3_STN", "output_node": "ASM3_STN", "buffer_capacity": 6, "initial_buffer": 3, "consume_period_s": 45.0, "low_threshold": 2},
        {"id": "QC_1", "kind": "qc", "input_node": "QC1_STN", "output_node": "QC1_STN", "buffer_capacity": 6, "initial_buffer": 5, "consume_period_s": 65.0, "low_threshold": 2},
    ]

    # Dynamic pallet obstacles staged intermittently inside central free-space plaza
    dynamic_obstacles = [
        {"id": "TP_PLAZA_MID", "center": [-5.5, 0.5], "size": [1.3, 1.3], "height": 1.0, "active_from_s": 15.0, "active_to_s": 1800.0},
        {"id": "TP_PLAZA_NORTH", "center": [4.2, 9.5], "size": [1.3, 1.3], "height": 1.0, "active_from_s": 30.0, "active_to_s": 1800.0},
    ]

    def route(route_id, points, speed, pause_s, pause_at="ends"):
        return {"id": route_id, "points": [[_r(x), _r(y)] for x, y in points], "speed": speed, "pause_s": pause_s, "pause_at": pause_at, "loop": False}

    workers = [
        route("plaza_crosswalk_mid", [(-9.5, 4.8), (9.5, 4.8)], 1.0, 3.0),
        route("plaza_crosswalk_south", [(-6.0, -14.0), (6.0, -14.0)], 1.1, 3.0),
        route("picker_wh_a2", [(-26.5, -3.7), (-22.0, -3.7), (-17.5, -3.7)], 0.8, 5.0, "points"),
        route("picker_wh_a3", [(-26.5, 1.3), (-22.0, 1.3), (-17.5, 1.3)], 0.8, 5.0, "points"),
        route("factory_cnc_tech", [(18.5, 11.5), (31.5, 11.5)], 0.9, 4.0),
        route("factory_asm_op", [(18.5, -1.2), (31.5, -1.2)], 0.9, 4.0),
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
        "racks": racks,
        "nodes": nodes,
        "edges": edges,
        "stations": stations,
        "docks": docks,
        "sectors": sectors,
        "workers": workers,
        "doors": doors,
        "cells": cells,
        "dynamic_obstacles": dynamic_obstacles,
    }


def generate(p: WarehouseParams | FactoryWarehouseParams) -> dict:
    if isinstance(p, FactoryWarehouseParams):
        return generate_factory_warehouse(p)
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
    "f1_factory_warehouse": FactoryWarehouseParams(
        id="f1_factory_warehouse",
        description="Smart factory + warehouse composite site (80 x 50 m): west racks & docks, center free-space plaza & charging bay, 2 automatic doors, east CNC/ASM/QC/Packing production cells.",
    ),
}


def dumps(layout: dict) -> str:
    """Stable text form (LF, 2-space indent) so the file hash only changes when the content does."""
    return json.dumps(layout, indent=2, ensure_ascii=False) + "\n"
