"""Показники експерименту (розд. 9 і табл. 7 розд. 10)."""
from cw32_core.geometry import distance


class MissionMetrics:
    def __init__(self, study_parameter: str, study_value):
        self.study = (study_parameter, study_value)
        self.travelled = 0.0          # фактично пройдена відстань за одометрією
        self.last_pos = None
        self.min_range = None         # найменше коректне значення LiDAR у польоті
        self.max_drift = 0.0          # найбільша розбіжність SLAM і /odometry у польоті
        self.plans = []               # статистика кожного планування
        self.initial = {}             # перший шлях до кожної точки (початковий маршрут)
        self.replans = 0
        self.errors = {}              # похибка кожної точки (формула 8)
        self.t_start = self.t_end = None
        self.result = "UNKNOWN"

    def on_odometry(self, pos, airborne: bool):
        if airborne and self.last_pos is not None:
            self.travelled += distance(self.last_pos, pos)
        self.last_pos = pos

    def on_drift(self, d: float):
        self.max_drift = max(self.max_drift, d)

    def on_scan(self, ranges, range_min, range_max):
        valid = [r for r in ranges if range_min < r < range_max]
        if valid and (self.min_range is None or min(valid) < self.min_range):
            self.min_range = min(valid)

    def on_plan(self, waypoint: int, stats: dict):
        self.plans.append(stats)
        if waypoint in self.initial:
            self.replans += 1  # заміна маршруту до тієї ж точки
        else:
            self.initial[waypoint] = stats

    def on_waypoint(self, index: int, target, actual):
        self.errors[index] = distance(target, actual)

    def on_state(self, t: float, state: str):
        if state == "TAKEOFF" and self.t_start is None:
            self.t_start = t  # початок зльоту
        if state in ("COMPLETED", "ABORTED", "FAILED_ON_GROUND"):
            self.t_end, self.result = t, state

    def summary(self) -> dict:
        def total(key):
            return sum(p.get(key, 0) for p in self.initial.values())

        times = [p["plan_time_ms"] for p in self.plans if "plan_time_ms" in p]
        errors = list(self.errors.values())
        return {
            "study_parameter": self.study[0], "study_value": self.study[1],
            "planned_length_m": total("planned_length_m"),
            "travelled_m": self.travelled,
            "plan_time_ms_total": sum(times),
            "plan_time_ms_max": max(times, default=0.0),
            "expanded_cells": total("expanded_cells"),
            "expanded_cells_all_plans": sum(p.get("expanded_cells", 0) for p in self.plans),
            "replans": self.replans,
            "straight_moves": total("straight_moves"),
            "diagonal_moves": total("diagonal_moves"),
            "turns": total("turns"),
            "mission_time_s": None if self.t_start is None or self.t_end is None else self.t_end - self.t_start,
            "min_distance_m": self.min_range,
            "max_slam_drift_m": self.max_drift,
            "waypoint_errors_m": {str(k): v for k, v in sorted(self.errors.items())},
            "max_waypoint_error_m": max(errors, default=None),
            "result": self.result,
            "success": self.result == "COMPLETED",
        }
