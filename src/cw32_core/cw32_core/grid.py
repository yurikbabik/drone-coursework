"""Карта для планування: OccupancyGrid -> сітка, відступ від перешкод, вартості.

Клітини як у nav_msgs/OccupancyGrid: 0 — вільна, 100 — зайнята, -1 — невідома.
Рядок сітки відповідає y, стовпець — x (формули 5-6).
"""
import math
from dataclasses import dataclass

import numpy as np

Cell = tuple[int, int]  # (рядок, стовпець)


@dataclass
class GridMap:
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray  # форма (height, width)

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Метри -> клітина (формули 5-6)."""
        return (math.floor((y - self.origin_y) / self.resolution),
                math.floor((x - self.origin_x) / self.resolution))

    def cell_to_world(self, cell: Cell) -> tuple[float, float]:
        """Клітина -> метри (центр клітини)."""
        return (self.origin_x + (cell[1] + 0.5) * self.resolution,
                self.origin_y + (cell[0] + 0.5) * self.resolution)

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.data.shape[0] and 0 <= cell[1] < self.data.shape[1]

    def padded(self, points, margin: float) -> "GridMap":
        """Додає невідомі клітини, щоб точки (старт, ціль) були всередині карти.

        Cartographer спочатку бачить лише частину лабіринту (розд. 8.1).
        """
        res = self.resolution
        h, w = self.data.shape
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        left = max(0, math.ceil((self.origin_x - min(xs) + margin) / res))
        bottom = max(0, math.ceil((self.origin_y - min(ys) + margin) / res))
        right = max(0, math.ceil((max(xs) + margin - self.origin_x) / res) - w)
        top = max(0, math.ceil((max(ys) + margin - self.origin_y) / res) - h)
        data = np.pad(self.data, ((bottom, top), (left, right)), constant_values=-1)
        return GridMap(res, self.origin_x - left * res, self.origin_y - bottom * res, data)


def inflate(mask: np.ndarray, radius: int) -> np.ndarray:
    """Розширює зайняті клітини на круг радіусом radius клітин."""
    h, w = mask.shape
    out = mask.copy()
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            if dr * dr + dc * dc <= radius * radius:
                # out[r + dr, c + dc] |= mask[r, c] — зсув маски
                out[max(dr, 0):h + min(dr, 0), max(dc, 0):w + min(dc, 0)] |= \
                    mask[max(-dr, 0):h + min(-dr, 0), max(-dc, 0):w + min(-dc, 0)]
    return out


@dataclass
class CostGrid:
    grid: GridMap
    blocked: np.ndarray  # True: перешкода або ближче за безпечний відступ
    cost: np.ndarray     # вартість входу в клітину: 1 — вільна, unknown_cost — невідома

    def is_free(self, cell: Cell) -> bool:
        return self.grid.in_bounds(cell) and not self.blocked[cell]


def build_cost_grid(grid: GridMap, margin: float, occupied_threshold: int = 65,
                    unknown_cost: float = 5.0) -> CostGrid:
    """Розширює перешкоди на відступ; невідомі клітини дозволені, але дорожчі (розд. 8.1)."""
    if margin < 0 or unknown_cost < 1:
        raise ValueError("відступ має бути >= 0, вартість невідомої клітини >= 1")
    blocked = inflate(grid.data >= occupied_threshold, math.ceil(margin / grid.resolution - 1e-9))
    return CostGrid(grid, blocked, np.where(grid.data < 0, float(unknown_cost), 1.0))
