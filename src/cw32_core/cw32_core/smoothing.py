"""Скорочення шляху A* з перевіркою, що не перетинаємо перешкод (розд. 8.3, табл. 6).

Режими: none — вимкнене, one_pass — одна ітерація, until_converged — до припинення змін.
"""
import math

from cw32_core.grid import Cell, CostGrid

MODES = ("none", "one_pass", "until_converged")


def segment_cells(a: Cell, b: Cell) -> list:
    """Клітини, через які проходить відрізок від центру a до центру b (без самої a)."""
    dr, dc = b[0] - a[0], b[1] - a[1]
    steps = 4 * max(abs(dr), abs(dc))  # крок чверть клітини, щоб не проскочити кут
    return [(math.floor(a[0] + 0.5 + dr * i / steps), math.floor(a[1] + 0.5 + dc * i / steps))
            for i in range(1, steps + 1)]


def line_of_sight(grid: CostGrid, a: Cell, b: Cell) -> bool:
    """Чи можна пролетіти прямо від центру клітини a до центру b."""
    return all(grid.is_free(c) for c in segment_cells(a, b))


def shortcut_pass(grid: CostGrid, points: list) -> tuple[list, bool]:
    """Один прохід: точку викидаємо, якщо з попередньої видно наступну."""
    out = [points[0]]
    for k in range(1, len(points) - 1):
        if not line_of_sight(grid, out[-1], points[k + 1]):
            out.append(points[k])
    out.append(points[-1])
    return out, len(out) != len(points)


def smooth_path(grid: CostGrid, cells: list, mode: str = "until_converged") -> list:
    """Вершини скороченого шляху (клітини)."""
    if mode not in MODES:
        raise ValueError(f"невідомий режим згладжування: {mode}")
    if mode == "none" or len(cells) <= 2:
        return list(cells)
    points, changed = shortcut_pass(grid, cells)
    while mode == "until_converged" and changed:
        points, changed = shortcut_pass(grid, points)
    return points
