"""Рух шляхом (FR-7) і перевірка перешкоди попереду за LiDAR (FR-10).

Швидкість залежить від залишку шляху: v = k_p · d, обмежена [min_speed, max_speed];
біля вершини повороту — не більше corner_speed.
"""
import math
from dataclasses import dataclass

from cw32_core.geometry import distance, path_length, point_segment_distance


@dataclass
class FollowerConfig:
    max_speed: float = 0.8      # гранична швидкість варіанта 32, м/с
    min_speed: float = 0.1      # мінімальна швидкість до досягнення цілі, м/с
    k_p: float = 0.8            # швидкість на метр залишку шляху, 1/с
    switch_radius: float = 0.3  # коли переходити до наступної вершини, м
    corner_speed: float = 0.4   # швидкість біля повороту, м/с


class PathTracker:
    def __init__(self, points, cfg: FollowerConfig):
        if len(points) < 2:
            raise ValueError("шлях має містити щонайменше 2 точки")
        if not 0 < cfg.min_speed <= cfg.corner_speed <= cfg.max_speed:
            raise ValueError("має бути 0 < min_speed <= corner_speed <= max_speed")
        self.points = list(points)
        self.cfg = cfg
        self.index = 1  # вершина, до якої зараз летимо

    def update(self, pos) -> tuple[float, float, float]:
        """Повертає (vx, vy, залишок шляху) у кадрі map."""
        last = len(self.points) - 1
        while self.index < last and distance(pos, self.points[self.index]) < self.cfg.switch_radius:
            self.index += 1
        target = self.points[self.index]
        to_target = distance(pos, target)
        remaining = to_target + path_length(self.points[self.index:])
        speed = min(self.cfg.max_speed, max(self.cfg.min_speed, self.cfg.k_p * remaining))
        if self.index < last:  # попереду поворот
            speed = min(speed, max(self.cfg.corner_speed, self.cfg.k_p * to_target))
        if to_target < 1e-6:
            return 0.0, 0.0, remaining
        return (speed * (target[0] - pos[0]) / to_target,
                speed * (target[1] - pos[1]) / to_target, remaining)


def scan_points(pos, yaw, ranges, angle_min, angle_increment, range_min, range_max) -> list:
    """Промені LiDAR -> точки в кадрі map; некоректні значення відкидаємо."""
    return [(pos[0] + r * math.cos(yaw + angle_min + i * angle_increment),
             pos[1] + r * math.sin(yaw + angle_min + i * angle_increment))
            for i, r in enumerate(ranges) if range_min < r < range_max]


def obstacle_ahead(pos, vertices, points, half_width: float, lookahead: float) -> float | None:
    """Відстань до найближчої точки скану в коридорі pos -> vertices (решта шляху) або None."""
    ahead = [pos] + list(vertices)
    hits = [distance(pos, q) for q in points
            if distance(pos, q) <= lookahead
            and any(point_segment_distance(q, a, b) <= half_width for a, b in zip(ahead, ahead[1:]))]
    return min(hits) if hits else None
