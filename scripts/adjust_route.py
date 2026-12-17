#!/usr/bin/env python3
"""Зсув точок маршруту, що лежать на стінах, і вибір кращого варіанта за A*.

Правило (уточнення викладача): точку, що лежить на стіні, зсувають лише по x
на `--shift` м від осі найближчої (вертикальної) стіни; y не змінюється.
Для кожної такої точки розглядаються обидва боки (ліворуч/праворуч), перебираються
всі комбінації, і обирається та, з якою сумарна довжина шляху A*
P1->P2->...->Pn найменша. A* — варіант A: 4-зв'язна сітка, манхеттенська
евристика, вага 1.0, вартість кроку 1 клітина; заборонені клітини, ближчі до стін
ніж `--margin`.

Результат: YAML нового маршруту, Markdown з описом змін, PNG з картою.

Приклад (варіант 32):
    python3 scripts/adjust_route.py --route config/routes/R04_original.yaml \\
        --world ~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf \\
        --margin 0.6 --shift 0.8 --out-route config/routes/R04_v32.yaml \\
        --out-md docs/route_changes.md --out-png docs/figures/R04_v32_route_astar.png
"""
from __future__ import annotations

import argparse
import heapq
import itertools
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_waypoints import Box2D, distance_field, load_walls, nearest_wall  # noqa: E402

Cell = tuple[int, int]


@dataclass
class Grid:
    lo: np.ndarray
    res: float
    free: np.ndarray

    def to_cell(self, x: float, y: float) -> Cell:
        return int((y - self.lo[1]) // self.res), int((x - self.lo[0]) // self.res)

    def to_xy(self, cell: Cell) -> tuple[float, float]:
        r, c = cell
        return self.lo[0] + (c + 0.5) * self.res, self.lo[1] + (r + 0.5) * self.res


@dataclass
class PlanResult:
    cells: list[Cell]
    expanded: int

    @property
    def steps(self) -> int:
        return len(self.cells) - 1


def astar_4(free: np.ndarray, start: Cell, goal: Cell) -> PlanResult | None:
    """A* на 4-зв'язній сітці з манхеттенською евристикою (w = 1.0)."""
    if not (free[start] and free[goal]):
        return None
    rows, cols = free.shape

    def h(cell: Cell) -> int:
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    g = {start: 0}
    parent: dict[Cell, Cell] = {}
    closed: set[Cell] = set()
    counter = itertools.count()          # стабільний порядок при рівних f
    heap = [(h(start), 0, next(counter), start)]
    while heap:
        _, neg_g, _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        g_cur = -neg_g                   # у купі -g: при рівних f першим глибший вузол
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return PlanResult(path[::-1], len(closed))
        r, c = cur
        for nxt in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            nr, nc = nxt
            if not (0 <= nr < rows and 0 <= nc < cols) or not free[nxt] or nxt in closed:
                continue
            ng = g_cur + 1
            if ng < g.get(nxt, 1 << 30):
                g[nxt] = ng
                parent[nxt] = cur
                heapq.heappush(heap, (ng + h(nxt), -ng, next(counter), nxt))
    return None


def plan_route(grid: Grid, points: list[tuple[float, float]]):
    """Плани для послідовних сегментів; None, якщо якийсь сегмент неможливий."""
    plans = []
    for a, b in zip(points[:-1], points[1:]):
        plan = astar_4(grid.free, grid.to_cell(*a), grid.to_cell(*b))
        if plan is None:
            return None
        plans.append(plan)
    return plans


def fmt(v: float) -> str:
    return f"{v:.2f}".replace(".", ",")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--route", type=Path, required=True, help="Початковий маршрут YAML")
    ap.add_argument("--world", type=Path, required=True)
    ap.add_argument("--model", default="maze")
    ap.add_argument("--x0", type=float, default=0.0)
    ap.add_argument("--y0", type=float, default=0.0)
    ap.add_argument("--margin", type=float, default=0.6)
    ap.add_argument("--shift", type=float, default=0.8, help="Відстань від осі стіни, м")
    ap.add_argument("--resolution", type=float, default=0.05)
    ap.add_argument("--out-route", type=Path, required=True)
    ap.add_argument("--out-md", type=Path, required=True)
    ap.add_argument("--out-png", type=Path, required=True)
    args = ap.parse_args()

    original = yaml.safe_load(args.route.read_text())
    offsets = [tuple(p) for p in original["waypoints_offset"]]
    walls = load_walls(args.world.expanduser(), args.model)

    corners = np.vstack([w.corners() for w in walls])
    lo = corners.min(axis=0) - 0.5
    hi = corners.max(axis=0) + 0.5
    res = args.resolution
    xs = np.arange(lo[0], hi[0], res) + res / 2
    ys = np.arange(lo[1], hi[1], res) + res / 2
    dist = distance_field(walls, *np.meshgrid(xs, ys))
    grid = Grid(lo, res, dist > args.margin)

    start = (args.x0, args.y0)
    old_xy = [(args.x0 - dx, args.y0 - dy) for dx, dy in offsets]

    # --- Точки на стінах і варіанти зсуву ---
    by_name = {w.name: w for w in walls}
    on_wall: dict[int, tuple[Box2D, float]] = {}
    for i, (x, y) in enumerate(old_xy):
        d, wname = nearest_wall(walls, x, y)
        if d <= 0.0:
            wall = by_name[wname]
            if not np.isclose(abs(np.sin(wall.yaw)), 1.0, atol=1e-6):
                raise SystemExit(f"P{i + 1}: стіна {wname} не вертикальна — зсув по x не допоможе")
            on_wall[i] = (wall, d)
    if not on_wall:
        print("Жодна точка не лежить на стіні — змін не потрібно.")
        return 0

    idx = sorted(on_wall)
    options = []
    for sides in itertools.product((-1, +1), repeat=len(idx)):
        pts = list(old_xy)
        for i, side in zip(idx, sides):
            pts[i] = (on_wall[i][0].cx + side * args.shift, old_xy[i][1])
        plans = plan_route(grid, pts)
        length = None if plans is None else round(sum(p.steps for p in plans) * res, 6)
        expanded = None if plans is None else sum(p.expanded for p in plans)
        options.append(dict(sides=sides, pts=pts, plans=plans, length=length, expanded=expanded))

    feasible = [o for o in options if o["length"] is not None]
    if not feasible:
        raise SystemExit("Жодна комбінація зсувів не дає досяжного маршруту")
    # Головний критерій — довжина; при рівності — менше розгорнутих клітин.
    best = min(feasible, key=lambda o: (o["length"], o["expanded"]))
    tie = [o for o in feasible if o is not best and o["length"] == best["length"]]
    new_xy = best["pts"]

    # --- Перевірка всіх точок і повний план зі стартом ---
    start_plan = astar_4(grid.free, grid.to_cell(*start), grid.to_cell(*new_xy[0]))
    seg_plans = best["plans"]
    checks = []
    for i, (x, y) in enumerate(new_xy):
        d, wname = nearest_wall(walls, x, y)
        checks.append(dict(d=d, wall=wname, free=bool(grid.free[grid.to_cell(x, y)])))
    all_ok = start_plan is not None and all(c["free"] and c["d"] > args.margin for c in checks)

    # --- YAML нового маршруту ---
    new_offsets = [[round(args.x0 - x, 3), round(args.y0 - y, 3)] for x, y in new_xy]
    changed = [f"P{i + 1}" for i in idx]
    route_doc = (
        f"# Маршрут {original['route_id']} для варіанта 32 зі зсунутими точками {', '.join(changed)}.\n"
        f"# Початковий маршрут: {args.route.name}. Опис змін: docs/route_changes.md.\n"
        "# Точки, що лежали на стінах maze, зсунуто лише по x на "
        f"{args.shift} м від осі стіни (y без змін);\n"
        "# бік зсуву обрано за мінімальною довжиною шляху A* P1->...->P5.\n"
        "# Зміщення (dx, dy), м, відносно старту: x = x0 - dx, y = y0 - dy.\n"
    )
    route_doc += yaml.safe_dump(
        {"route_id": f"{original['route_id']}_v32", "base_route": original["route_id"],
         "waypoints_offset": new_offsets},
        allow_unicode=True, sort_keys=False, default_flow_style=None,
    )
    args.out_route.write_text(route_doc, encoding="utf-8")

    # --- Markdown ---
    side_name = {-1: "ліворуч (−x)", +1: "праворуч (+x)"}
    md = [
        "# Зміни маршруту R04 (варіант 32)",
        "",
        "Підстава: уточнення викладача — точку маршруту, що лежить на стіні, змінюють до польоту "
        "й описують у пояснювальній записці.",
        "",
        f"Умови перевірки: світ `{args.world.name}` (модель `{args.model}`), старт "
        f"(x0; y0) = ({fmt(args.x0)}; {fmt(args.y0)}) м, абсолютні координати x = x0 − Δx, "
        f"y = y0 − Δy; безпечний відступ {fmt(args.margin)} м; сітка {fmt(res)} м; A* "
        "(4 сусіди, манхеттенська евристика, w = 1,0).",
        "",
        f"Правило зміни: зсув лише по x на {fmt(args.shift)} м від осі стіни, y без змін. "
        f"Стіни мають товщину 0,20 м, тож до поверхні стіни лишається {fmt(args.shift - 0.1)} м "
        f"> {fmt(args.margin)} м.",
        "",
        "## Змінені точки",
        "",
        "| Точка | Було (Δx; Δy), м | Було (x; y), м | Відстань до стіни було, м | Стало (Δx; Δy), м "
        "| Стало (x; y), м | Відстань до стіни стало, м | Бік зсуву | Причина |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for i, side in zip(idx, best["sides"]):
        wall, d_old = on_wall[i]
        ox, oy = old_xy[i]
        nx, ny = new_xy[i]
        md.append(
            f"| P{i + 1} | ({fmt(offsets[i][0])}; {fmt(offsets[i][1])}) | ({fmt(ox)}; {fmt(oy)}) | "
            f"{fmt(d_old)} (всередині {wall.name}) | ({fmt(new_offsets[i][0])}; {fmt(new_offsets[i][1])}) | "
            f"({fmt(nx)}; {fmt(ny)}) | {fmt(checks[i]['d'])} ({checks[i]['wall']}) | {side_name[side]} | "
            f"точка на осі стіни {wall.name} (x = {fmt(wall.cx)} м), недосяжна з відступом |"
        )
    md += [
        "",
        "## Вибір боку зсуву",
        "",
        "| Варіант | " + " | ".join(f"P{i + 1} (x), м" for i in idx)
        + " | Довжина A* P1→P5, м | Розгорнуті клітини P1→P5 | Обрано |",
        "|---|" + "---|" * len(idx) + "---|---|---|",
    ]
    for n, o in enumerate(options, start=1):
        cols = " | ".join(f"{fmt(o['pts'][i][0])} ({side_name[s].split()[0]})"
                          for i, s in zip(idx, o["sides"]))
        length = "недосяжний" if o["length"] is None else fmt(o["length"])
        exp = "—" if o["expanded"] is None else str(o["expanded"])
        md.append(f"| {n} | {cols} | {length} | {exp} | {'**так**' if o is best else ''} |")
    md += ["", "Критерій вибору: мінімальна довжина шляху A* P1→P5 (сегмент Старт→P1 від зсувів "
           "не залежить)."]
    if tie:
        md.append("Кілька варіантів мають однакову довжину; серед них обрано варіант із меншою "
                  "кількістю розгорнутих клітин (менший час планування, показник розділу 10 методички).")

    seg_rows = [("Старт", "P1", start_plan)] + [
        (f"P{k + 1}", f"P{k + 2}", p) for k, p in enumerate(seg_plans)
    ]
    total_p = sum(p.steps for p in seg_plans) * res
    total_all = total_p + (start_plan.steps * res if start_plan else float("nan"))
    md += [
        "",
        "## Перевірка нового маршруту",
        "",
        "| Точка | (x; y), м | Відстань до найближчої стіни, м | Стіна | Досяжна з відступом |",
        "|---|---|---|---|---|",
    ]
    for i, ((x, y), c) in enumerate(zip(new_xy, checks)):
        md.append(f"| P{i + 1} | ({fmt(x)}; {fmt(y)}) | {fmt(c['d'])} | {c['wall']} | "
                  f"{'так' if c['free'] and c['d'] > args.margin else 'ні'} |")
    md += [
        "",
        "| Сегмент | Довжина шляху A*, м | Розгорнуті клітини |",
        "|---|---|---|",
    ]
    for a, b, p in seg_rows:
        md.append(f"| {a} → {b} | {fmt(p.steps * res)} | {p.expanded} |")
    md += [
        f"| **P1 → P5** | **{fmt(total_p)}** | |",
        f"| **Старт → P5** | **{fmt(total_all)}** | |",
        "",
        f"Підсумок: усі {len(new_xy)} точок досяжні з відступом {fmt(args.margin)} м — "
        f"{'так' if all_ok else 'НІ'}.",
        "",
        "Довжини — це сирі 4-зв'язні шляхи A* без скорочення/згладжування; "
        "фактичний шлях після згладжування буде коротшим.",
        "",
        f"Рисунок: `{args.out_png.as_posix()}`.",
        "",
        "Відтворення (без симуляції):",
        "",
        "```",
        "python3 scripts/adjust_route.py --route config/routes/R04_original.yaml \\",
        "    --world ~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf \\",
        f"    --margin {args.margin} --shift {args.shift} --out-route {args.out_route.as_posix()} \\",
        f"    --out-md {args.out_md.as_posix()} --out-png {args.out_png.as_posix()}",
        "```",
    ]
    args.out_md.parent.mkdir(parents=True, exist_ok=True)
    args.out_md.write_text("\n".join(md) + "\n", encoding="utf-8")

    # --- PNG ---
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Polygon

    fig, ax = plt.subplots(figsize=(9, 9), dpi=130)
    zone = np.where(dist <= 0, 0, np.where(dist <= args.margin, 1, 0))
    ax.imshow(zone, origin="lower", extent=(lo[0], hi[0], lo[1], hi[1]),
              cmap=ListedColormap(["#ffffff", "#f6e2c2"]), interpolation="nearest")
    for w in walls:
        ax.add_patch(Polygon(w.corners(), closed=True, color="#333333"))
    colors = plt.cm.viridis(np.linspace(0.0, 0.85, len(seg_rows)))
    for (a, b, p), col in zip(seg_rows, colors):
        xy = np.array([grid.to_xy(c) for c in p.cells])
        ax.plot(xy[:, 0], xy[:, 1], "-", color=col, lw=2, label=f"A* {a}→{b}: {fmt(p.steps * res)} м")
    for i, (x, y) in enumerate(old_xy):
        if i in on_wall:
            ax.plot(x, y, "o", color="#9e9e9e", ms=10, mec="#616161")
            away = 1 if new_xy[i][0] < x else -1   # підпис з боку, протилежного зсуву
            ax.annotate(f"P{i + 1} було", (x, y), xytext=(10 * away, -3), textcoords="offset points",
                        color="#616161", fontsize=8, ha="left" if away > 0 else "right")
            ax.annotate("", xy=new_xy[i], xytext=(x, y),
                        arrowprops=dict(arrowstyle="->", color="#9e9e9e", lw=1))
    ax.plot([], [], "o", color="#9e9e9e", mec="#616161", label="стара точка (на стіні)")
    ax.plot(*start, "s", color="#2ca02c", ms=10, mec="black", label="Старт")
    for i, (x, y) in enumerate(new_xy):
        changed_pt = i in on_wall
        ax.plot(x, y, "o", color="#d62728" if changed_pt else "#1f77b4", ms=10, mec="black", zorder=5)
        ax.annotate(f"P{i + 1}", (x, y), xytext=(7, -12), textcoords="offset points",
                    fontsize=10, weight="bold", zorder=6)
    ax.plot([], [], "o", color="#1f77b4", mec="black", label="точка без змін")
    ax.plot([], [], "o", color="#d62728", mec="black", label="зсунута точка")
    ax.add_patch(Polygon([[0, 0]], color="#f6e2c2", label=f"зона відступу {fmt(args.margin)} м"))
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_aspect("equal")
    ax.set_xlabel("x світу, м"); ax.set_ylabel("y світу, м")
    ax.set_title(f"Маршрут R04 (варіант 32) після зсуву {', '.join(changed)}; "
                 f"A* P1→P5 = {fmt(total_p)} м")
    ax.grid(True, lw=0.3, alpha=0.5)
    ax.legend(loc="upper right", fontsize=7.5)
    args.out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out_png, bbox_inches="tight")

    print("\n".join(md))
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
