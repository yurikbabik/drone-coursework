import random

import pytest

from conftest import make_grid
from cw32_core.grid import build_cost_grid
from cw32_core.pipeline import PlanningConfig, count_moves, path_blocked, plan_path
from cw32_core.planners import AStarPlanner
from cw32_core.smoothing import line_of_sight, smooth_path

OPEN = ["." * 10] * 6
WALL = ["..........", "..........", "....#.....", "....#.....", "..........", ".........."]


def test_line_of_sight():
    costs = build_cost_grid(make_grid(WALL), margin=0)
    assert line_of_sight(costs, (0, 0), (0, 9))
    assert not line_of_sight(costs, (2, 0), (3, 9))
    assert line_of_sight(costs, (1, 1), (1, 1))


def test_smoothing_modes():
    costs = build_cost_grid(make_grid(WALL), margin=0)
    raw = AStarPlanner().plan(costs, (2, 0), (2, 9)).cells
    none = smooth_path(costs, raw, "none")
    one = smooth_path(costs, raw, "one_pass")
    full = smooth_path(costs, raw, "until_converged")
    assert none == raw
    assert len(full) <= len(one) < len(raw) and full[0] == raw[0] and full[-1] == raw[-1]
    assert all(line_of_sight(costs, a, b) for a, b in zip(full, full[1:]))
    assert smooth_path(costs, raw[:2]) == raw[:2]
    with pytest.raises(ValueError):
        smooth_path(costs, raw, "spline")


def test_count_moves():
    assert count_moves([(0, 0), (0, 1), (1, 2), (2, 2)]) == (2, 1)
    assert count_moves([(0, 0)]) == (0, 0)


def test_plan_path_ok_with_stats():
    out = plan_path(AStarPlanner(), make_grid(WALL), (0.5, 2.5), (9.5, 2.5), PlanningConfig(safety_margin=0))
    assert out.success and out.points[0] == (0.5, 2.5) and out.points[-1] == (9.5, 2.5)
    s = out.stats
    assert s["diagonal_moves"] == 0 and s["straight_moves"] >= 9 and s["turns"] >= 1
    assert s["raw_length_m"] >= s["planned_length_m"] > 9 and s["plan_time_ms"] > 0


def test_plan_path_goal_outside_known_map_goes_through_unknown():
    out = plan_path(AStarPlanner(), make_grid(OPEN), (0.5, 0.5), (14.5, 0.5), PlanningConfig(safety_margin=0))
    assert out.success and out.points[-1] == (14.5, 0.5)


def test_plan_path_start_inside_margin_escapes():
    out = plan_path(AStarPlanner(), make_grid(WALL), (3.5, 2.5), (0.5, 5.5), PlanningConfig(safety_margin=1.0))
    assert out.success


def test_plan_path_failures():
    cfg = PlanningConfig(safety_margin=1.0, escape_radius=0.0)
    out = plan_path(AStarPlanner(), make_grid(WALL), (0.5, 0.5), (4.5, 2.5), cfg)
    assert not out.success and "ціль" in out.reason
    out = plan_path(AStarPlanner(), make_grid(WALL), (4.5, 2.5), (0.5, 0.5), cfg)
    assert not out.success and "дрона" in out.reason
    closed = make_grid(["..#..", "..#..", "..#.."])
    out = plan_path(AStarPlanner(), closed, (0.5, 1.5), (4.5, 1.5), PlanningConfig(safety_margin=0))
    assert not out.success and out.reason == "шлях не існує"


def test_path_blocked_by_new_wall():
    costs = build_cost_grid(make_grid(WALL, resolution=1.0), margin=0)
    assert path_blocked(costs, [(0.5, 2.5), (9.5, 2.5)])
    assert not path_blocked(costs, [(0.5, 0.5), (9.5, 0.5)])
    assert not path_blocked(costs, [(4.5, 2.5), (4.5, 5.5)], skip=1.5)   # старт у стіні пропускаємо
    assert not path_blocked(costs, [(0.5, 0.5), (30.5, 0.5)])             # поза картою — невідомо
    assert not path_blocked(costs, [(0.5, 0.5)])


def test_fresh_plan_is_never_blocked_on_the_same_map():
    """Регресія Т2: шлях впритул до зони відступу, origin не кратний кроку, точки на межі клітин."""
    rng = random.Random(3)
    for _ in range(40):
        rows = ["".join("#" if rng.random() < 0.08 else "." for _ in range(40)) for _ in range(30)]
        grid = make_grid(rows, resolution=0.05, origin=(-1.21, -1.25))
        start = (rng.uniform(-1.2, 0.8), rng.uniform(-1.2, 0.2))
        goal = (rng.uniform(-1.2, 0.8), rng.uniform(-1.2, 0.2))
        out = plan_path(AStarPlanner(), grid, start, goal, PlanningConfig(safety_margin=0.1))
        if out.success:
            assert not path_blocked(build_cost_grid(grid, 0.1), out.points)


def test_block_tolerance_hysteresis():
    """Шлях по межі зони відступу (як його прокладає планувальник з відступом 0,6 м). Стіна «наросла»
    на клітину: з повним відступом шлях блокується, з відступом мінус 0,1 м (monitor) — ні."""
    wall_x = 20                                          # стіна в стовпці 20 (x = 1,00..1,05 м)
    rows = ["." * wall_x + "#" + "." * 19] * 40
    path = [(0.375, 0.2), (0.375, 1.8)]                  # центр клітини 7: 0,6 м до краю стіни
    assert not path_blocked(build_cost_grid(make_grid(rows, 0.05), 0.6, 51), path)
    grown = ["." * (wall_x - 1) + "##" + "." * 19] * 40
    assert path_blocked(build_cost_grid(make_grid(grown, 0.05), 0.6, 51), path)
    assert not path_blocked(build_cost_grid(make_grid(grown, 0.05), 0.5, 51), path)
