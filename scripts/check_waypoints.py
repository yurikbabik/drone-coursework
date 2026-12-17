#!/usr/bin/env python3
"""Статична перевірка точок маршруту за моделлю світу Gazebo (без симуляції).

Для кожної точки обчислює:
  * абсолютні координати x = x0 - dx, y = y0 - dy;
  * відстань до найближчої стіни (від'ємна — точка всередині стіни);
  * чи лежить точка на стіні;
  * чи досяжна точка з безпечним відступом (4-зв'язна сітка, як в алгоритмі A
    варіанта 32): клітина вільна, якщо відстань від її центру до стін > відступ.
    Досяжність перевіряється послідовно: старт -> P1 -> P2 -> ... -> Pn.
Зберігає PNG з картою стін, зоною відступу й точками та таблицю Markdown.

Приклад:
    python3 scripts/check_waypoints.py --route config/routes/R04_original.yaml \
        --world ~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf \
        --margin 0.6 --out docs/figures/R04_waypoints_maze.png
"""
from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class Box2D:
    """Прямокутник стіни в площині XY світу."""

    name: str
    cx: float
    cy: float
    yaw: float
    half_x: float
    half_y: float

    def signed_distance(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Знакова відстань до прямокутника (< 0 — всередині)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        lx = c * (x - self.cx) + s * (y - self.cy)
        ly = -s * (x - self.cx) + c * (y - self.cy)
        qx = np.abs(lx) - self.half_x
        qy = np.abs(ly) - self.half_y
        outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
        inside = np.minimum(np.maximum(qx, qy), 0.0)
        return outside + inside

    def corners(self) -> np.ndarray:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        local = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * [self.half_x, self.half_y]
        rot = np.array([[c, -s], [s, c]])
        return local @ rot.T + [self.cx, self.cy]


def parse_pose(element: ET.Element | None) -> tuple[float, float, float]:
    """Повертає (x, y, yaw) з тегу <pose>, враховуючи degrees="true"."""
    if element is None or not (element.text or "").strip():
        return 0.0, 0.0, 0.0
    vals = [float(v) for v in element.text.split()]
    vals += [0.0] * (6 - len(vals))
    yaw = vals[5]
    if element.get("degrees", "false").lower() == "true":
        yaw = math.radians(yaw)
    return vals[0], vals[1], yaw


def compose(parent: tuple[float, float, float], child: tuple[float, float, float]):
    px, py, pyaw = parent
    cx, cy, cyaw = child
    c, s = math.cos(pyaw), math.sin(pyaw)
    return px + c * cx - s * cy, py + s * cx + c * cy, pyaw + cyaw


def load_walls(world_file: Path, model_name: str) -> list[Box2D]:
    """Читає колізійні box-и вказаної моделі з SDF (2D-проєкція)."""
    root = ET.parse(world_file).getroot()
    model = next(
        (m for m in root.iter("model") if m.get("name") == model_name), None
    )
    if model is None:
        raise ValueError(f"У {world_file} немає моделі '{model_name}'")
    model_pose = parse_pose(model.find("pose"))
    walls = []
    for link in model.findall("link"):
        link_pose = compose(model_pose, parse_pose(link.find("pose")))
        for col in link.findall("collision"):
            box = col.find("geometry/box/size")
            if box is None:
                continue
            sx, sy, _ = (float(v) for v in box.text.split())
            cx, cy, yaw = compose(link_pose, parse_pose(col.find("pose")))
            walls.append(Box2D(link.get("name", "?"), cx, cy, yaw, sx / 2, sy / 2))
    if not walls:
        raise ValueError("Не знайдено жодної стіни (collision/box)")
    return walls


def distance_field(walls, x, y):
    d = np.full(np.broadcast(x, y).shape, np.inf)
    for wall in walls:
        d = np.minimum(d, wall.signed_distance(x, y))
    return d


def nearest_wall(walls, x, y):
    dists = [(float(w.signed_distance(np.array(x), np.array(y))), w.name) for w in walls]
    return min(dists)


def bfs_4(free: np.ndarray, start: tuple[int, int], goal: tuple[int, int]) -> int | None:
    """Кількість кроків 4-зв'язного найкоротшого шляху або None."""
    if not (free[start] and free[goal]):
        return None
    rows, cols = free.shape
    dist = np.full(free.shape, -1, dtype=np.int32)
    dist[start] = 0
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        if (r, c) == goal:
            return int(dist[r, c])
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and free[nr, nc] and dist[nr, nc] < 0:
                dist[nr, nc] = dist[r, c] + 1
                queue.append((nr, nc))
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--route", type=Path, required=True)
    ap.add_argument("--world", type=Path, required=True)
    ap.add_argument("--model", default="maze")
    ap.add_argument("--x0", type=float, default=0.0, help="Старт дрона X у світі, м")
    ap.add_argument("--y0", type=float, default=0.0, help="Старт дрона Y у світі, м")
    ap.add_argument("--margin", type=float, default=0.6, help="Безпечний відступ, м")
    ap.add_argument("--resolution", type=float, default=0.05, help="Клітина сітки, м")
    ap.add_argument("--out", type=Path, required=True, help="PNG з картою")
    ap.add_argument("--table", type=Path, help="Markdown-таблиця (типово поруч з PNG)")
    args = ap.parse_args()

    route = yaml.safe_load(args.route.read_text())
    offsets = route["waypoints_offset"]
    walls = load_walls(args.world.expanduser(), args.model)

    # Сітка, що охоплює всі стіни.
    corners = np.vstack([w.corners() for w in walls])
    lo = corners.min(axis=0) - 0.5
    hi = corners.max(axis=0) + 0.5
    res = args.resolution
    xs = np.arange(lo[0], hi[0], res) + res / 2
    ys = np.arange(lo[1], hi[1], res) + res / 2
    gx, gy = np.meshgrid(xs, ys)                    # рядок = y, стовпець = x
    dist = distance_field(walls, gx, gy)
    free = dist > args.margin

    def to_cell(x, y):
        return int((y - lo[1]) // res), int((x - lo[0]) // res)

    start = (args.x0, args.y0)
    points = [(args.x0 - dx, args.y0 - dy) for dx, dy in offsets]

    rows = []
    prev_xy, prev_ok = start, bool(free[to_cell(*start)])
    start_d, start_w = nearest_wall(walls, *start)
    for i, ((dx, dy), (x, y)) in enumerate(zip(offsets, points), start=1):
        d, wname = nearest_wall(walls, x, y)
        on_wall = d <= 0.0
        clear = d > args.margin
        steps = bfs_4(free, to_cell(*prev_xy), to_cell(x, y)) if prev_ok else None
        reachable = steps is not None
        from_start = bfs_4(free, to_cell(*start), to_cell(x, y))
        rows.append(dict(i=i, dx=dx, dy=dy, x=x, y=y, d=d, wall=wname, on_wall=on_wall,
                         clear=clear, reachable=reachable,
                         from_start=None if from_start is None else from_start * res,
                         path=None if steps is None else steps * res))
        # Якщо точка недосяжна, наступну перевіряємо від неї ж (як від цілі),
        # щоб оцінити кожен сегмент окремо, але лише коли вона у вільній зоні.
        prev_xy, prev_ok = (x, y), clear

    # ----- Таблиця -----
    yes_no = {True: "так", False: "ні"}
    lines = [
        f"Маршрут {route['route_id']}, світ `{args.world.name}`, старт ({args.x0:.2f}; {args.y0:.2f}), "
        f"відступ {args.margin:.2f} м, сітка {res:.2f} м, 4-зв'язність.",
        f"Відстань старту до найближчої стіни: {start_d:.2f} м ({start_w}).",
        "",
        "| Точка | (Δx; Δy), м | (x; y), м | Відстань до стіни, м | Найближча стіна | На стіні | Вільна зона ≥ відступу | Досяжна від старту | 4-шлях від старту, м | Досяжна від попередньої | 4-шлях від попередньої, м |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        path_txt = "—" if r["path"] is None else "%.2f" % r["path"]
        fs_txt = "—" if r["from_start"] is None else "%.2f" % r["from_start"]
        lines.append(
            f"| P{r['i']} | ({r['dx']:.1f}; {r['dy']:.1f}) | ({r['x']:.2f}; {r['y']:.2f}) | "
            f"{r['d']:.2f} | {r['wall']} | {yes_no[r['on_wall']]} | {yes_no[r['clear']]} | "
            f"{yes_no[r['from_start'] is not None]} | {fs_txt} | {yes_no[r['reachable']]} | {path_txt} |"
        )
    table = "\n".join(lines)
    print(table)
    table_path = args.table or args.out.with_suffix(".md")
    table_path.parent.mkdir(parents=True, exist_ok=True)
    table_path.write_text(table + "\n", encoding="utf-8")

    # ----- Рисунок -----
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Polygon

    fig, ax = plt.subplots(figsize=(9, 9), dpi=130)
    zone = np.where(dist <= 0, 2, np.where(dist <= args.margin, 1, 0))
    ax.imshow(zone, origin="lower", extent=(lo[0], hi[0], lo[1], hi[1]),
              cmap=ListedColormap(["#ffffff", "#f6d7a7", "#ffffff"]), interpolation="nearest")
    for w in walls:
        ax.add_patch(Polygon(w.corners(), closed=True, color="#333333"))
    path_xy = np.array([start] + points)
    ax.plot(path_xy[:, 0], path_xy[:, 1], "--", color="#1f77b4", lw=1, alpha=0.7)
    ax.plot(*start, marker="s", color="#2ca02c", ms=9, label="Старт (x0; y0)")
    for r in rows:
        color = "#d62728" if r["on_wall"] else ("#ff7f0e" if r["from_start"] is None else "#1f77b4")
        ax.plot(r["x"], r["y"], "o", color=color, ms=9, mec="black")
        ax.annotate(f"P{r['i']}\n{r['d']:.2f} м", (r["x"], r["y"]), textcoords="offset points",
                    xytext=(8, 6), fontsize=9)
    ax.plot([], [], "o", color="#1f77b4", mec="black", label="досяжна з відступом")
    ax.plot([], [], "o", color="#ff7f0e", mec="black", label="недосяжна з відступом")
    ax.plot([], [], "o", color="#d62728", mec="black", label="на стіні")
    ax.add_patch(Polygon([[0, 0]], color="#f6d7a7", label=f"зона відступу {args.margin:.1f} м"))
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_xlabel("x світу, м"); ax.set_ylabel("y світу, м")
    ax.set_title(f"Маршрут {route['route_id']} у світі maze (x = x0 − Δx, y = y0 − Δy)")
    ax.grid(True, lw=0.3, alpha=0.5)
    ax.legend(loc="upper right", fontsize=8)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, bbox_inches="tight")
    print(f"\nPNG: {args.out}\nТаблиця: {table_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
