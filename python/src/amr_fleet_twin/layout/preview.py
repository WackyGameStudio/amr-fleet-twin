"""Top-view PNG of a layout (racks, conveyors, sectors, travel graph, docks, stations, worker routes)."""

from __future__ import annotations

import math
from pathlib import Path

from PIL import Image, ImageDraw

from .schema import Layout

COLORS = {
    "floor": (236, 236, 232),
    "wall": (60, 60, 60),
    "rack": (90, 120, 170),
    "conveyor": (120, 120, 120),
    "machine": (75, 95, 110),
    "charger": (40, 165, 110),
    "door": (220, 160, 40),
    "temp_pallet": (180, 125, 65),
    "forbidden": (230, 120, 120),
    "speed_limit": (250, 220, 150),
    "worker_zone": (250, 200, 120),
    "free_space": (175, 225, 245),
    "warehouse_zone": (210, 215, 230),
    "factory_zone": (215, 230, 215),
    "charging_zone": (180, 235, 200),
    "double": (70, 70, 70),
    "single": (40, 140, 90),
    "oneway": (200, 90, 30),
    "waypoint": (70, 70, 70),
    "pickup": (40, 140, 90),
    "station": (200, 60, 160),
    "dock": (30, 150, 220),
    "park": (120, 120, 200),
    "worker": (230, 60, 60),
}


def render(layout: Layout, px_per_m: float = 24.0, margin_m: float = 1.0) -> Image.Image:
    b = layout.bounds
    width = int(math.ceil((b.sx + 2 * margin_m) * px_per_m))
    height = int(math.ceil((b.sy + 2 * margin_m) * px_per_m))
    image = Image.new("RGB", (width, height), (255, 255, 255))
    draw = ImageDraw.Draw(image, "RGBA")

    def px(x: float, y: float) -> tuple[float, float]:
        return ((x - b.xmin + margin_m) * px_per_m, (b.ymax + margin_m - y) * px_per_m)

    def rect(box, fill, outline=None):
        x0, y0 = px(box.xmin, box.ymax)
        x1, y1 = px(box.xmax, box.ymin)
        draw.rectangle([x0, y0, x1, y1], fill=fill, outline=outline)

    rect(b, COLORS["floor"])
    for sector in layout.sectors:
        draw.polygon([px(*p) for p in sector.polygon], fill=COLORS[sector.kind] + (110,), outline=COLORS[sector.kind] + (255,))
    for wall in layout.walls:
        rect(wall, COLORS["wall"])
    for box in layout.racks:
        rect(box, COLORS[box.kind], outline=(40, 40, 40))
    for obs in layout.dynamic_obstacles:
        x0, y0 = px(obs.cx - obs.sx / 2, obs.cy + obs.sy / 2)
        x1, y1 = px(obs.cx + obs.sx / 2, obs.cy - obs.sy / 2)
        draw.rectangle([x0, y0, x1, y1], fill=COLORS["temp_pallet"], outline=(120, 70, 20))
    for door in layout.doors:
        x0, y0 = px(door.cx - door.sx / 2, door.cy + door.sy / 2)
        x1, y1 = px(door.cx + door.sx / 2, door.cy - door.sy / 2)
        draw.rectangle([x0, y0, x1, y1], fill=COLORS["door"], outline=(140, 80, 0))

    for edge in layout.edges:
        a, c = layout.nodes[edge.a], layout.nodes[edge.b]
        color = COLORS["oneway"] if edge.oneway else COLORS[edge.lane]
        draw.line([px(a.x, a.y), px(c.x, c.y)], fill=color, width=3 if edge.lane == "double" else 2)
        if edge.oneway:
            # arrow head at 60 % of the edge
            mx, my = a.x + 0.6 * (c.x - a.x), a.y + 0.6 * (c.y - a.y)
            angle = math.atan2(c.y - a.y, c.x - a.x)
            size = 0.45
            left = (mx - size * math.cos(angle - 0.5), my - size * math.sin(angle - 0.5))
            right = (mx - size * math.cos(angle + 0.5), my - size * math.sin(angle + 0.5))
            draw.polygon([px(mx, my), px(*left), px(*right)], fill=color)

    for route in layout.workers:
        points = [px(*p) for p in route.points]
        if route.loop:
            points.append(points[0])
        draw.line(points, fill=COLORS["worker"] + (200,), width=2)
        for x, y in points:
            draw.ellipse([x - 3, y - 3, x + 3, y + 3], fill=COLORS["worker"])

    for node in layout.nodes.values():
        x, y = px(node.x, node.y)
        r = 5 if node.kind != "waypoint" else 3
        draw.ellipse([x - r, y - r, x + r, y + r], fill=COLORS[node.kind])
        if node.kind in ("station", "dock", "park"):
            draw.text((x + 6, y - 6), node.id, fill=(20, 20, 20))
    return image


def save_preview(layout: Layout, path: Path, px_per_m: float = 24.0) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    render(layout, px_per_m).save(path)
    return path
