"""Перешкоди для сценаріїв Т3 (статична, до зльоту) і Т4 (динамічна, під час польоту).

Місце перевіряється за справжньою геометрією світу (SDF): не на стіні, не на дроні,
не в цільовій точці, і обхід з безпечним відступом існує (розд. 9).
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from cw32_core.geometry import distance, path_length, point_at_distance
from cw32_core.grid import GridMap
from cw32_core.pipeline import PlanningConfig, plan_path


@dataclass
class Box:
    """Прямокутник у площині XY (стіна або перешкода)."""
    cx: float
    cy: float
    yaw: float
    half_x: float
    half_y: float

    def signed_distance(self, x, y):
        """Відстань від точки (або масивів точок) до прямокутника; < 0 — всередині."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        qx = np.abs(c * (x - self.cx) + s * (y - self.cy)) - self.half_x
        qy = np.abs(-s * (x - self.cx) + c * (y - self.cy)) - self.half_y
        return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0)


def _pose(el) -> tuple[float, float, float]:
    """(x, y, yaw) з тегу <pose>; кут у градусах, якщо degrees="true"."""
    v = [float(t) for t in (el.text.split() if el is not None and el.text else [])] + [0.0] * 6
    yaw = math.radians(v[5]) if el is not None and el.get("degrees") == "true" else v[5]
    return v[0], v[1], yaw


def load_walls(sdf_path: str, model: str = "maze") -> list[Box]:
    """Колізійні box-и моделі лабіринту: поза ланки + поза колізії."""
    walls = []
    root = ET.parse(sdf_path).getroot()
    for m in root.iter("model"):
        if m.get("name") != model:
            continue
        for link in m.findall("link"):
            lx, ly, lyaw = _pose(link.find("pose"))
            for col in link.findall("collision"):
                size = col.find("geometry/box/size")
                if size is None:
                    continue
                cx, cy, cyaw = _pose(col.find("pose"))
                sx, sy = (float(t) for t in size.text.split()[:2])
                walls.append(Box(lx + cx * math.cos(lyaw) - cy * math.sin(lyaw),
                                 ly + cx * math.sin(lyaw) + cy * math.cos(lyaw), lyaw + cyaw, sx / 2, sy / 2))
    if not walls:
        raise ValueError(f"у {sdf_path} немає стін моделі '{model}'")
    return walls


def rasterize(boxes: list[Box], resolution: float = 0.05, pad: float = 1.0) -> GridMap:
    """Повністю відома карта світу: 100 — всередині прямокутника, 0 — вільно."""
    ext = [max(b.half_x, b.half_y) for b in boxes]
    lo_x = min(b.cx - e for b, e in zip(boxes, ext)) - pad
    lo_y = min(b.cy - e for b, e in zip(boxes, ext)) - pad
    w = math.ceil((max(b.cx + e for b, e in zip(boxes, ext)) + pad - lo_x) / resolution)
    h = math.ceil((max(b.cy + e for b, e in zip(boxes, ext)) + pad - lo_y) / resolution)
    xs, ys = np.meshgrid(lo_x + (np.arange(w) + 0.5) * resolution, lo_y + (np.arange(h) + 0.5) * resolution)
    inside = np.zeros((h, w), dtype=bool)
    for b in boxes:
        inside |= b.signed_distance(xs, ys) <= 0
    return GridMap(resolution, lo_x, lo_y, np.where(inside, 100, 0))


def check_obstacle(x, y, size, walls, drone, targets, planner, cfg: PlanningConfig) -> str:
    """Порожній рядок — місце підходить; інакше причина відмови."""
    half_diag = size / 2 * math.sqrt(2)
    if min(float(w.signed_distance(x, y)) for w in walls) <= half_diag:
        return "на стіні"
    if distance((x, y), drone) <= half_diag + cfg.safety_margin:
        return "на дроні"
    if any(distance((x, y), t) <= half_diag + cfg.safety_margin for t in targets):
        return "у цільовій точці"
    world = rasterize(walls + [Box(x, y, 0.0, size / 2, size / 2)])
    stops = [drone] + list(targets)
    for a, b in zip(stops, stops[1:]):
        if not plan_path(planner, world, a, b, cfg).success:
            return "немає обходу з безпечним відступом"
    return ""


def choose_dynamic(rng, path, drone, targets, walls, size, planner, cfg: PlanningConfig,
                   margin_along: float = 1.0, attempts: int = 30):
    """Випадкове місце на решті шляху; повертає (x, y, спроба) або None.

    Центр зсуваємо вбік від шляху не більше ніж на size/2: перешкода все одно
    перетинає шлях, але у вузькому коридорі лишає обхід з одного боку.
    """
    length = path_length(path)
    if length <= 2 * margin_along:
        return None
    for attempt in range(1, attempts + 1):
        s = rng.uniform(margin_along, length - margin_along)
        (x, y), (x2, y2) = point_at_distance(path, s), point_at_distance(path, s + 0.01)
        side = rng.uniform(-size / 2, size / 2) / max(distance((x, y), (x2, y2)), 1e-9)
        x, y = x - (y2 - y) * side, y + (x2 - x) * side   # зсув перпендикулярно до шляху
        if not check_obstacle(x, y, size, walls, drone, targets, planner, cfg):
            return x, y, attempt
    return None
