"""Конвеєр планування: карта -> вартості -> алгоритм -> скорочення -> показники.

Тут же перевірка, чи заблоковано вже побудований шлях новою картою (FR-9).
"""
import time
from collections import deque
from dataclasses import dataclass, field

from cw32_core.geometry import count_turns, distance, path_length, point_at_distance
from cw32_core.grid import CostGrid, GridMap, build_cost_grid
from cw32_core.planners import PathPlanner
from cw32_core.smoothing import segment_cells, smooth_path


@dataclass
class PlanningConfig:
    safety_margin: float = 0.6       # безпечний відступ, м (варіант 32)
    occupied_threshold: int = 65     # клітина з таким значенням і більше — перешкода
    unknown_cost: float = 5.0        # вартість входу в невідому клітину
    smoothing: str = "until_converged"
    escape_radius: float = 1.0       # пошук вільної клітини, якщо дрон у зоні відступу, м


@dataclass
class PlanOutput:
    success: bool
    reason: str = ""
    points: list = field(default_factory=list)  # вершини шляху в метрах (для виконання)
    stats: dict = field(default_factory=dict)   # показники табл. 7


def nearest_free(grid: CostGrid, cell, max_steps: int):
    """Найближча вільна клітина пошуком у ширину (дрон міг опинитися в зоні відступу)."""
    queue, seen = deque([(cell, 0)]), {cell}
    while queue:
        cur, depth = queue.popleft()
        if grid.is_free(cur):
            return cur
        for nxt in ((cur[0] + 1, cur[1]), (cur[0] - 1, cur[1]), (cur[0], cur[1] + 1), (cur[0], cur[1] - 1)):
            if depth < max_steps and nxt not in seen and grid.grid.in_bounds(nxt):
                seen.add(nxt)
                queue.append((nxt, depth + 1))
    return None


def count_moves(cells) -> tuple[int, int]:
    """(горизонтальні й вертикальні, діагональні) переходи між сусідніми клітинами."""
    diagonal = sum(1 for a, b in zip(cells, cells[1:]) if a[0] != b[0] and a[1] != b[1])
    return len(cells) - 1 - diagonal, diagonal


def plan_path(planner: PathPlanner, grid: GridMap, start, goal, cfg: PlanningConfig) -> PlanOutput:
    """Побудувати шлях від start до goal (метри) на поточній карті."""
    t0 = time.perf_counter()
    grid = grid.padded([start, goal], cfg.safety_margin + 1.0)  # ціль може бути поза картою
    costs = build_cost_grid(grid, cfg.safety_margin, cfg.occupied_threshold, cfg.unknown_cost)
    goal_cell = grid.world_to_cell(*goal)
    start_cell = nearest_free(costs, grid.world_to_cell(*start), round(cfg.escape_radius / grid.resolution))
    if not costs.is_free(goal_cell):
        return PlanOutput(False, "ціль у перешкоді або ближче за відступ")
    if start_cell is None:
        return PlanOutput(False, "біля дрона немає вільної клітини")
    result = planner.plan(costs, start_cell, goal_cell)
    if not result.success:
        return PlanOutput(False, result.reason, stats={"expanded_cells": result.expanded})
    vertices = smooth_path(costs, result.cells, cfg.smoothing)
    # Перша вершина — фактичне положення дрона, остання — точна ціль.
    points = [tuple(start)] + [grid.cell_to_world(c) for c in vertices[1:-1]] + [tuple(goal)]
    straight, diagonal = count_moves(result.cells)
    stats = {
        "plan_time_ms": (time.perf_counter() - t0) * 1000.0,  # від карти й цілі до шляху
        "expanded_cells": result.expanded,
        "raw_length_m": (len(result.cells) - 1 - diagonal + 2 ** 0.5 * diagonal) * grid.resolution,
        "planned_length_m": path_length(points),
        "straight_moves": straight,
        "diagonal_moves": diagonal,
        "turns": count_turns(points),
    }
    return PlanOutput(True, "", points, stats)


def path_blocked(costs: CostGrid, points, skip: float = 0.3) -> bool:
    """Чи потрапляє шлях у перешкоду або зону відступу на новій карті (FR-9).

    Перші skip метрів не перевіряємо: дрон може якраз вилітати із зони відступу.
    Відрізки перевіряються між клітинами вершин так само, як при згладжуванні (segment_cells):
    точка на межі двох клітин інакше могла б потрапити то у вільну, то в заблоковану клітину,
    і монітор забраковував би щойно побудований шлях. Клітини поза картою — невідомі, дозволені.
    """
    if len(points) < 2:
        return False
    start = point_at_distance(points, skip) if distance(points[0], points[1]) > skip else points[1]
    rest = points[1:] if distance(points[0], points[1]) > skip else points[2:]
    g = costs.grid
    cells = [g.world_to_cell(*p) for p in [start] + list(rest)]
    return any(g.in_bounds(c) and costs.blocked[c] for a, b in zip(cells, cells[1:]) for c in segment_cells(a, b))
