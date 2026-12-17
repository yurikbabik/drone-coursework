"""Замінні планувальники (NFR-8): інтерфейс PathPlanner, A* і реєстр алгоритмів.

Варіант 32 — алгоритм A: A*, 4 сусіди, манхеттенська евристика, вага 1,0.
Новий алгоритм = новий клас-нащадок PathPlanner + рядок у PLANNERS.
"""
import heapq
import itertools
import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

from cw32_core.grid import Cell, CostGrid

SQRT2 = math.sqrt(2.0)
HEURISTICS = {
    "manhattan": lambda dr, dc: abs(dr) + abs(dc),
    "diagonal": lambda dr, dc: max(abs(dr), abs(dc)) + (SQRT2 - 1) * min(abs(dr), abs(dc)),
    "zero": lambda dr, dc: 0.0,  # Dijkstra
}


@dataclass
class PlanResult:
    success: bool
    cells: list = field(default_factory=list)  # клітини від старту до цілі
    expanded: int = 0                          # розгорнуті клітини (табл. 7)
    reason: str = ""


class PathPlanner(ABC):
    @abstractmethod
    def plan(self, grid: CostGrid, start: Cell, goal: Cell) -> PlanResult:
        """Знайти шлях по незаблокованих клітинах."""


class AStarPlanner(PathPlanner):
    def __init__(self, neighbors: int = 4, heuristic: str = "manhattan", weight: float = 1.0):
        if neighbors not in (4, 8) or heuristic not in HEURISTICS or weight < 0:
            raise ValueError("некоректні параметри A*")
        self.h = HEURISTICS[heuristic]
        self.weight = weight
        self.moves = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        if neighbors == 8:
            self.moves += [(1, 1), (1, -1), (-1, 1), (-1, -1)]

    def plan(self, grid: CostGrid, start: Cell, goal: Cell) -> PlanResult:
        if not grid.is_free(start) or not grid.is_free(goal):
            return PlanResult(False, reason="старт або ціль заблоковані")
        g = {start: 0.0}
        parent = {}
        closed = set()
        order = itertools.count()  # однаковий порядок при рівних f
        heap = [(0.0, 0.0, next(order), start)]  # (f, -g, номер, клітина): f = g + w·h
        while heap:
            _, neg_g, _, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            closed.add(cur)
            if cur == goal:  # відновлюємо шлях за батьками
                path = [cur]
                while path[-1] in parent:
                    path.append(parent[path[-1]])
                return PlanResult(True, path[::-1], len(closed))
            for dr, dc in self.moves:
                nxt = (cur[0] + dr, cur[1] + dc)
                if nxt in closed or not grid.is_free(nxt):
                    continue
                diag = dr != 0 and dc != 0
                # Діагональ крізь кут перешкоди заборонена (розд. 8.2).
                if diag and not (grid.is_free((cur[0] + dr, cur[1])) and grid.is_free((cur[0], cur[1] + dc))):
                    continue
                ng = -neg_g + (SQRT2 if diag else 1.0) * grid.cost[nxt]
                if ng < g.get(nxt, math.inf):
                    g[nxt] = ng
                    parent[nxt] = cur
                    f = ng + self.weight * self.h(nxt[0] - goal[0], nxt[1] - goal[1])
                    heapq.heappush(heap, (f, -ng, next(order), nxt))
        return PlanResult(False, [], len(closed), "шлях не існує")


PLANNERS = {
    "astar": AStarPlanner,  # варіант A (32): параметри з config/planner.yaml
    "weighted_astar": lambda **kw: AStarPlanner(**{"neighbors": 8, "heuristic": "diagonal", "weight": 1.5, **kw}),
    "dijkstra": lambda **kw: AStarPlanner(**{"neighbors": 8, "heuristic": "zero", "weight": 0.0, **kw}),
}


def create_planner(name: str, **params) -> PathPlanner:
    if name not in PLANNERS:
        raise ValueError(f"невідомий алгоритм '{name}', доступні: {sorted(PLANNERS)}")
    return PLANNERS[name](**params)


def timed_plan(planner: PathPlanner, grid: CostGrid, start: Cell, goal: Cell):
    """Виконати планування й повернути (результат, час у мс)."""
    t0 = time.perf_counter()
    result = planner.plan(grid, start, goal)
    return result, (time.perf_counter() - t0) * 1000.0
