"""Warehouse layout files (``layouts/*.json``, format ``amrtwin-layout`` v1): data model, loading, validation.

One file defines everything the twin needs about a site: walls, racks, the travel graph (nodes and edges with
lane rules), stations, charging docks, map sectors and worker routes. The UE builder, the fleet logic, the
previews and the experiments all read the same file.

Frame: right-handed, metres, x east, y north, z up (ROS REP 103). Headings in degrees, counter-clockwise from +x.
"""

from __future__ import annotations

import hashlib
import json
import math
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

LAYOUT_FORMAT = "amrtwin-layout"
FORMAT_VERSION = 1

NODE_KINDS = ("waypoint", "pickup", "station", "dock", "park")
OBSTACLE_KINDS = ("rack", "conveyor", "machine", "charger")
LANES = ("double", "single")
SECTOR_KINDS = ("forbidden", "speed_limit", "worker_zone", "free_space", "warehouse_zone", "factory_zone", "charging_zone")


class LayoutFormatError(ValueError):
    """A layout file is malformed or inconsistent."""


@dataclass(frozen=True)
class Box:
    """Axis-aligned rectangle (racks and walls are axis-aligned in v1)."""

    id: str
    cx: float
    cy: float
    sx: float
    sy: float
    height: float
    kind: str = "rack"

    @property
    def xmin(self) -> float:
        return self.cx - self.sx / 2

    @property
    def xmax(self) -> float:
        return self.cx + self.sx / 2

    @property
    def ymin(self) -> float:
        return self.cy - self.sy / 2

    @property
    def ymax(self) -> float:
        return self.cy + self.sy / 2

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return self.xmin - margin < x < self.xmax + margin and self.ymin - margin < y < self.ymax + margin


@dataclass(frozen=True)
class Node:
    id: str
    x: float
    y: float
    kind: str = "waypoint"
    heading_deg: float | None = None


@dataclass(frozen=True)
class Edge:
    a: str
    b: str
    oneway: bool = False
    lane: str = "double"
    width: float = 3.0
    speed_limit: float | None = None
    corridor: str | None = None
    corridor_tolerance: float = 0.0


@dataclass(frozen=True)
class Door:
    id: str
    node: str
    cx: float
    cy: float
    sx: float
    sy: float
    open_s: float = 1.5
    hold_s: float = 4.0


@dataclass(frozen=True)
class ProductionCell:
    id: str
    kind: str
    input_node: str
    output_node: str
    buffer_capacity: int = 6
    initial_buffer: int = 4
    consume_period_s: float = 45.0
    low_threshold: int = 2


@dataclass(frozen=True)
class DynamicObstacle:
    id: str
    cx: float
    cy: float
    sx: float
    sy: float
    height: float = 1.0
    active_from_s: float = -1.0
    active_to_s: float = -1.0


@dataclass(frozen=True)
class Station:
    id: str
    node: str
    transfer_s: float


@dataclass(frozen=True)
class Dock:
    id: str
    node: str


@dataclass(frozen=True)
class Sector:
    id: str
    kind: str
    polygon: tuple[tuple[float, float], ...]
    speed_limit: float | None = None

    def contains(self, x: float, y: float) -> bool:
        """Even-odd point in polygon."""
        inside = False
        points = self.polygon
        for i in range(len(points)):
            x1, y1 = points[i]
            x2, y2 = points[(i + 1) % len(points)]
            if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
        return inside


WORKER_PAUSE_AT = ("ends", "points")


@dataclass(frozen=True)
class WorkerRoute:
    """Polyline a worker walks back and forth (or around, if loop), pausing at the ends or at every point."""

    id: str
    points: tuple[tuple[float, float], ...]
    speed: float
    pause_s: float
    loop: bool
    pause_at: str = "ends"


@dataclass(frozen=True)
class Layout:
    id: str
    description: str
    bounds: Box
    wall_height: float
    walls: tuple[Box, ...]
    racks: tuple[Box, ...]
    nodes: dict[str, Node]
    edges: tuple[Edge, ...]
    stations: tuple[Station, ...]
    docks: tuple[Dock, ...]
    sectors: tuple[Sector, ...]
    workers: tuple[WorkerRoute, ...]
    doors: tuple[Door, ...] = ()
    cells: tuple[ProductionCell, ...] = ()
    dynamic_obstacles: tuple[DynamicObstacle, ...] = ()
    params: dict[str, Any] = field(default_factory=dict)
    source_sha256: str = ""

    def adjacency(self) -> dict[str, list[str]]:
        """Directed travel graph (one-way edges only from a to b)."""
        out: dict[str, list[str]] = {node_id: [] for node_id in self.nodes}
        for edge in self.edges:
            out[edge.a].append(edge.b)
            if not edge.oneway:
                out[edge.b].append(edge.a)
        return out

    def nodes_of_kind(self, kind: str) -> list[Node]:
        return [node for node in self.nodes.values() if node.kind == kind]

    def edge_length(self, edge: Edge) -> float:
        a, b = self.nodes[edge.a], self.nodes[edge.b]
        return math.hypot(b.x - a.x, b.y - a.y)


# --------------------------------------------------------------------------- loading
def _get(obj: dict, key: str, where: str, kind: type | tuple[type, ...], default: Any = ...) -> Any:
    if key not in obj:
        if default is ...:
            raise LayoutFormatError(f"{where}.{key}: missing")
        return default
    value = obj[key]
    if isinstance(value, bool) and kind in (int, float, (int, float)):
        raise LayoutFormatError(f"{where}.{key}: expected a number")
    if not isinstance(value, kind):
        raise LayoutFormatError(f"{where}.{key}: expected {kind}")
    return value


def _box(obj: dict, where: str, default_height: float) -> Box:
    center = _get(obj, "center", where, list)
    size = _get(obj, "size", where, list)
    if len(center) != 2 or len(size) != 2:
        raise LayoutFormatError(f"{where}: center and size need 2 numbers")
    if size[0] <= 0 or size[1] <= 0:
        raise LayoutFormatError(f"{where}.size: must be > 0")
    kind = _get(obj, "kind", where, str, "rack")
    if kind not in OBSTACLE_KINDS:
        raise LayoutFormatError(f"{where}.kind: '{kind}' not in {OBSTACLE_KINDS}")
    return Box(
        kind=kind,
        id=_get(obj, "id", where, str, ""),
        cx=float(center[0]),
        cy=float(center[1]),
        sx=float(size[0]),
        sy=float(size[1]),
        height=float(_get(obj, "height", where, (int, float), default_height)),
    )


def parse_layout(data: dict, source_sha256: str = "") -> Layout:
    if data.get("format") != LAYOUT_FORMAT or data.get("format_version") != FORMAT_VERSION:
        raise LayoutFormatError(f"expected format {LAYOUT_FORMAT} v{FORMAT_VERSION}")
    bounds_obj = _get(data, "bounds", "$", dict)
    bounds = _box({"id": "bounds", **bounds_obj}, "$.bounds", 0.0)
    wall_height = float(_get(data, "wall_height", "$", (int, float), 3.0))

    walls = tuple(_box(w, f"$.walls[{i}]", wall_height) for i, w in enumerate(_get(data, "walls", "$", list, [])))
    racks = tuple(_box(r, f"$.racks[{i}]", 2.5) for i, r in enumerate(_get(data, "racks", "$", list)))

    nodes: dict[str, Node] = {}
    for i, n in enumerate(_get(data, "nodes", "$", list)):
        where = f"$.nodes[{i}]"
        node_id = _get(n, "id", where, str)
        if node_id in nodes:
            raise LayoutFormatError(f"{where}.id: duplicate '{node_id}'")
        kind = _get(n, "kind", where, str, "waypoint")
        if kind not in NODE_KINDS:
            raise LayoutFormatError(f"{where}.kind: '{kind}' not in {NODE_KINDS}")
        heading = _get(n, "heading_deg", where, (int, float), None)
        nodes[node_id] = Node(node_id, float(_get(n, "x", where, (int, float))), float(_get(n, "y", where, (int, float))), kind, heading)

    edges = []
    for i, e in enumerate(_get(data, "edges", "$", list)):
        where = f"$.edges[{i}]"
        a, b = _get(e, "a", where, str), _get(e, "b", where, str)
        for end in (a, b):
            if end not in nodes:
                raise LayoutFormatError(f"{where}: unknown node '{end}'")
        if a == b:
            raise LayoutFormatError(f"{where}: self loop")
        lane = _get(e, "lane", where, str, "double")
        if lane not in LANES:
            raise LayoutFormatError(f"{where}.lane: '{lane}' not in {LANES}")
        speed = _get(e, "speed_limit", where, (int, float), None)
        edges.append(
            Edge(
                a,
                b,
                bool(_get(e, "oneway", where, bool, False)),
                lane,
                float(_get(e, "width", where, (int, float), 3.0)),
                float(speed) if speed is not None else None,
                _get(e, "corridor", where, str, None),
                float(_get(e, "corridor_tolerance", where, (int, float), 0.0)),
            )
        )

    stations = tuple(
        Station(_get(s, "id", f"$.stations[{i}]", str), _get(s, "node", f"$.stations[{i}]", str), float(_get(s, "transfer_s", f"$.stations[{i}]", (int, float), 5.0)))
        for i, s in enumerate(_get(data, "stations", "$", list, []))
    )
    docks = tuple(Dock(_get(d, "id", f"$.docks[{i}]", str), _get(d, "node", f"$.docks[{i}]", str)) for i, d in enumerate(_get(data, "docks", "$", list, [])))
    for ref in (*stations, *docks):
        if ref.node not in nodes:
            raise LayoutFormatError(f"{ref.id}: unknown node '{ref.node}'")

    sectors = []
    for i, s in enumerate(_get(data, "sectors", "$", list, [])):
        where = f"$.sectors[{i}]"
        kind = _get(s, "kind", where, str)
        if kind not in SECTOR_KINDS:
            raise LayoutFormatError(f"{where}.kind: '{kind}' not in {SECTOR_KINDS}")
        polygon = tuple((float(p[0]), float(p[1])) for p in _get(s, "polygon", where, list))
        if len(polygon) < 3:
            raise LayoutFormatError(f"{where}.polygon: needs at least 3 points")
        speed = _get(s, "speed_limit", where, (int, float), None)
        if kind == "speed_limit" and speed is None:
            raise LayoutFormatError(f"{where}.speed_limit: required for speed_limit sectors")
        sectors.append(Sector(_get(s, "id", where, str), kind, polygon, float(speed) if speed is not None else None))

    workers = tuple(
        WorkerRoute(
            _get(w, "id", f"$.workers[{i}]", str),
            tuple((float(p[0]), float(p[1])) for p in _get(w, "points", f"$.workers[{i}]", list)),
            float(_get(w, "speed", f"$.workers[{i}]", (int, float), 1.2)),
            float(_get(w, "pause_s", f"$.workers[{i}]", (int, float), 2.0)),
            bool(_get(w, "loop", f"$.workers[{i}]", bool, False)),
            _get(w, "pause_at", f"$.workers[{i}]", str, "ends"),
        )
        for i, w in enumerate(_get(data, "workers", "$", list, []))
    )

    doors = []
    for i, d in enumerate(_get(data, "doors", "$", list, [])):
        where = f"$.doors[{i}]"
        node_ref = _get(d, "node", where, str)
        if node_ref not in nodes:
            raise LayoutFormatError(f"{where}.node: unknown node '{node_ref}'")
        c = _get(d, "center", where, list)
        s = _get(d, "size", where, list)
        doors.append(
            Door(
                _get(d, "id", where, str),
                node_ref,
                float(c[0]),
                float(c[1]),
                float(s[0]),
                float(s[1]),
                float(_get(d, "open_s", where, (int, float), 1.5)),
                float(_get(d, "hold_s", where, (int, float), 4.0)),
            )
        )

    cells = []
    for i, c in enumerate(_get(data, "cells", "$", list, [])):
        where = f"$.cells[{i}]"
        in_node = _get(c, "input_node", where, str)
        out_node = _get(c, "output_node", where, str, in_node)
        for n in (in_node, out_node):
            if n not in nodes:
                raise LayoutFormatError(f"{where}: unknown node '{n}'")
        cells.append(
            ProductionCell(
                _get(c, "id", where, str),
                _get(c, "kind", where, str, "assembly"),
                in_node,
                out_node,
                int(_get(c, "buffer_capacity", where, (int, float), 6)),
                int(_get(c, "initial_buffer", where, (int, float), 4)),
                float(_get(c, "consume_period_s", where, (int, float), 45.0)),
                int(_get(c, "low_threshold", where, (int, float), 2)),
            )
        )

    dyn_obs = []
    for i, o in enumerate(_get(data, "dynamic_obstacles", "$", list, [])):
        where = f"$.dynamic_obstacles[{i}]"
        b = _box({**o, "kind": "rack"}, where, 1.0)
        dyn_obs.append(
            DynamicObstacle(
                b.id,
                b.cx,
                b.cy,
                b.sx,
                b.sy,
                b.height,
                float(_get(o, "active_from_s", where, (int, float), -1.0)),
                float(_get(o, "active_to_s", where, (int, float), -1.0)),
            )
        )

    return Layout(
        id=_get(data, "id", "$", str),
        description=_get(data, "description", "$", str, ""),
        bounds=bounds,
        wall_height=wall_height,
        walls=walls,
        racks=racks,
        nodes=nodes,
        edges=tuple(edges),
        stations=stations,
        docks=docks,
        sectors=tuple(sectors),
        workers=workers,
        doors=tuple(doors),
        cells=tuple(cells),
        dynamic_obstacles=tuple(dyn_obs),
        params=_get(data, "params", "$", dict, {}),
        source_sha256=source_sha256,
    )


def load_layout(path: Path, validate: bool = True) -> Layout:
    raw = Path(path).read_bytes()
    layout = parse_layout(json.loads(raw), hashlib.sha256(raw).hexdigest())
    if validate:
        problems = validate_layout(layout)
        if problems:
            raise LayoutFormatError(f"{path}: " + "; ".join(problems))
    return layout


# --------------------------------------------------------------------------- validation
def _segment_hits_box(x1: float, y1: float, x2: float, y2: float, box: Box, margin: float) -> bool:
    """Liang-Barsky clip of a segment against the box grown by margin."""
    xmin, xmax, ymin, ymax = box.xmin - margin, box.xmax + margin, box.ymin - margin, box.ymax + margin
    dx, dy = x2 - x1, y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x1 - xmin), (dx, xmax - x1), (-dy, y1 - ymin), (dy, ymax - y1)):
        if abs(p) < 1e-12:
            if q < 0:
                return False
            continue
        t = q / p
        if p < 0:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 > t1:
            return False
    return t1 - t0 > 1e-9


def _segments_intersect(a: Node, b: Node, c: Node, d: Node) -> bool:
    """Proper or touching intersection of segments ab and cd (collinear overlap counts)."""

    def orient(p: Node, q: Node, r: Node) -> float:
        return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)

    def on_segment(p: Node, q: Node, r: Node) -> bool:
        return min(p.x, q.x) - 1e-9 <= r.x <= max(p.x, q.x) + 1e-9 and min(p.y, q.y) - 1e-9 <= r.y <= max(p.y, q.y) + 1e-9

    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    eps = 1e-9
    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and ((o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)):
        return True
    return any(
        abs(o) <= eps and on_segment(p, q, r)
        for o, p, q, r in ((o1, a, b, c), (o2, a, b, d), (o3, c, d, a), (o4, c, d, b))
    )


def reachable(adjacency: dict[str, list[str]], start: str) -> set[str]:
    seen = {start}
    queue = deque([start])
    while queue:
        for nxt in adjacency[queue.popleft()]:
            if nxt not in seen:
                seen.add(nxt)
                queue.append(nxt)
    return seen


def validate_layout(layout: Layout, clearance: float | None = None) -> list[str]:
    """Consistency checks. Returns human-readable problems (empty list = valid)."""
    problems: list[str] = []
    half_width = clearance if clearance is not None else float(layout.params.get("robot_half_width", 0.3))
    b = layout.bounds

    for node in layout.nodes.values():
        if not b.contains(node.x, node.y, -half_width):
            problems.append(f"node {node.id} outside the bounds (with clearance)")
        for rack in layout.racks:
            if rack.contains(node.x, node.y, half_width):
                problems.append(f"node {node.id} inside rack {rack.id} (with clearance)")

    for edge in layout.edges:
        a, c = layout.nodes[edge.a], layout.nodes[edge.b]
        for rack in layout.racks:
            if _segment_hits_box(a.x, a.y, c.x, c.y, rack, half_width - 1e-6):
                problems.append(f"edge {edge.a}-{edge.b} crosses rack {rack.id}")
        if edge.width < 2 * half_width:
            problems.append(f"edge {edge.a}-{edge.b} narrower than the robot")

    seen_pairs: set[tuple[str, str]] = set()
    for edge in layout.edges:
        pair = tuple(sorted((edge.a, edge.b)))
        if pair in seen_pairs:
            problems.append(f"duplicate edge {pair[0]}-{pair[1]}")
        seen_pairs.add(pair)

    # Traffic control reserves nodes and corridors only: travel paths may meet only at shared nodes, and nodes must be
    # far enough apart that robots standing on two different nodes cannot touch.
    min_spacing = float(layout.params.get("min_node_spacing", 1.2))
    node_list = list(layout.nodes.values())
    for i, n1 in enumerate(node_list):
        for n2 in node_list[i + 1 :]:
            if math.hypot(n1.x - n2.x, n1.y - n2.y) < min_spacing:
                problems.append(f"nodes {n1.id} and {n2.id} closer than {min_spacing} m")
    for i, e1 in enumerate(layout.edges):
        for e2 in layout.edges[i + 1 :]:
            if {e1.a, e1.b} & {e2.a, e2.b}:
                continue
            if _segments_intersect(layout.nodes[e1.a], layout.nodes[e1.b], layout.nodes[e2.a], layout.nodes[e2.b]):
                problems.append(f"edges {e1.a}-{e1.b} and {e2.a}-{e2.b} cross without a shared node")

    corridors: dict[str, list[Edge]] = {}
    for edge in layout.edges:
        if edge.corridor:
            corridors.setdefault(edge.corridor, []).append(edge)
    for corridor, members in corridors.items():
        if len({e.oneway for e in members}) > 1:
            problems.append(f"corridor {corridor} mixes one-way and two-way edges")
        # A corridor is a simple chain: at most two edges per node, exactly two chain ends.
        degree: dict[str, int] = {}
        for e in members:
            degree[e.a] = degree.get(e.a, 0) + 1
            degree[e.b] = degree.get(e.b, 0) + 1
        if any(d > 2 for d in degree.values()) or sum(1 for d in degree.values() if d == 1) != 2:
            problems.append(f"corridor {corridor} is not a simple chain")

    # Every node must reach every other node (one-way rules included), otherwise orders can strand robots.
    adjacency = layout.adjacency()
    if layout.nodes:
        first = next(iter(layout.nodes))
        forward = reachable(adjacency, first)
        reverse_adj: dict[str, list[str]] = {n: [] for n in layout.nodes}
        for src, dsts in adjacency.items():
            for dst in dsts:
                reverse_adj[dst].append(src)
        backward = reachable(reverse_adj, first)
        stranded = sorted(set(layout.nodes) - (forward & backward))
        if stranded:
            problems.append(f"graph not strongly connected: {', '.join(stranded[:8])}{'...' if len(stranded) > 8 else ''}")

    worker_radius = 0.25
    for route in layout.workers:
        if len(route.points) < 2:
            problems.append(f"worker route {route.id} needs at least 2 points")
        if route.pause_at not in WORKER_PAUSE_AT:
            problems.append(f"worker route {route.id}: pause_at '{route.pause_at}' not in {WORKER_PAUSE_AT}")
        for x, y in route.points:
            if not b.contains(x, y, -worker_radius):
                problems.append(f"worker route {route.id} leaves the floor")
        for (x1, y1), (x2, y2) in zip(route.points, route.points[1:]):
            for box in (*layout.racks, *layout.walls):
                if _segment_hits_box(x1, y1, x2, y2, box, worker_radius - 1e-6):
                    problems.append(f"worker route {route.id} runs into {box.id or box.kind}")

    for station in layout.stations:
        if layout.nodes[station.node].kind != "station":
            problems.append(f"station {station.id} node {station.node} is not a station node")
    for dock in layout.docks:
        if layout.nodes[dock.node].kind != "dock":
            problems.append(f"dock {dock.id} node {dock.node} is not a dock node")
    return problems
