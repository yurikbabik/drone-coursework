import random
from collections import deque

import numpy as np
import pytest

from conftest import make_grid
from cw32_core.grid import build_cost_grid, inflate
from cw32_core.planners import AStarPlanner, create_planner


def bfs_steps(costs, start, goal):
    """Еталон: найкоротший 4-зв'язний шлях пошуком у ширину."""
    dist, q = {start: 0}, deque([start])
    while q:
        cur = q.popleft()
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (cur[0] + d[0], cur[1] + d[1])
            if nxt not in dist and costs.is_free(nxt):
                dist[nxt] = dist[cur] + 1
                q.append(nxt)
    return dist.get(goal)


def test_world_cell_conversion_formulas_5_6():
    grid = make_grid(["...", "..."], resolution=0.5, origin=(-1.0, 2.0))
    assert grid.world_to_cell(-1.0, 2.0) == (0, 0)
    assert grid.world_to_cell(-0.01, 2.99) == (1, 1)
    assert grid.world_to_cell(-1.01, 2.0) == (0, -1)  # поза картою зліва
    assert grid.cell_to_world((1, 2)) == (0.25, 2.75)
    assert not grid.in_bounds((2, 0)) and grid.in_bounds((1, 2))


def test_padded_keeps_old_cells_and_adds_unknown():
    grid = make_grid(["#."], resolution=1.0)
    big = grid.padded([(5.5, -2.5)], margin=1.0)
    assert big.data[big.world_to_cell(0.5, 0.5)] == 100      # стара клітина на своєму місці
    assert big.in_bounds(big.world_to_cell(5.5, -2.5))
    assert big.data[big.world_to_cell(5.5, -2.5)] == -1
    assert grid.padded([(0.5, 0.5)], 0.0).data.shape == (1, 2)


def test_inflate_disk_and_zero_radius():
    mask = np.zeros((7, 7), dtype=bool)
    mask[3, 3] = True
    out = inflate(mask, 2)
    assert out[3, 1] and out[1, 3] and out[4, 4] and not out[1, 1]   # круг, не квадрат
    assert inflate(mask, 0).sum() == 1
    edge = np.zeros((3, 3), dtype=bool)
    edge[0, 0] = True
    assert inflate(edge, 1).sum() == 3                                # біля краю без помилок


def test_cost_grid_margin_unknown_and_errors():
    costs = build_cost_grid(make_grid(["#....", "??..."]), margin=1.0, unknown_cost=4.0)
    assert costs.blocked[0, 1] and not costs.blocked[0, 2]
    assert costs.cost[1, 3] == 1.0 and costs.cost[1, 0] == 4.0
    with pytest.raises(ValueError):
        build_cost_grid(make_grid(["."]), margin=-1)
    with pytest.raises(ValueError):
        build_cost_grid(make_grid(["."]), margin=0, unknown_cost=0.5)


def test_astar_variant_a_finds_shortest_4_connected_path():
    costs = build_cost_grid(make_grid([".....", ".###.", "....."]), margin=0)
    res = AStarPlanner().plan(costs, (0, 0), (2, 0))
    assert res.success and res.cells[0] == (0, 0) and res.cells[-1] == (2, 0)
    assert len(res.cells) - 1 == bfs_steps(costs, (0, 0), (2, 0))
    assert all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(res.cells, res.cells[1:]))


def test_astar_matches_bfs_on_random_maps():
    rng = random.Random(7)
    for _ in range(30):
        rows = ["".join("#" if rng.random() < 0.25 else "." for _ in range(12)) for _ in range(10)]
        costs = build_cost_grid(make_grid(rows), margin=0)
        free = [(r, c) for r in range(10) for c in range(12) if costs.is_free((r, c))]
        a, b = rng.sample(free, 2)
        res, ref = AStarPlanner().plan(costs, a, b), bfs_steps(costs, a, b)
        assert res.success == (ref is not None)
        if res.success:
            assert len(res.cells) - 1 == ref


def test_astar_start_equals_goal_and_failures():
    costs = build_cost_grid(make_grid(["..#..", "..#.."]), margin=0)
    assert AStarPlanner().plan(costs, (0, 0), (0, 0)).cells == [(0, 0)]
    res = AStarPlanner().plan(costs, (0, 0), (0, 4))
    assert not res.success and res.reason == "шлях не існує" and res.expanded == 4
    assert not AStarPlanner().plan(costs, (0, 2), (0, 0)).success     # старт у стіні
    assert not AStarPlanner().plan(costs, (0, 0), (9, 9)).success     # ціль поза картою


def test_unknown_cells_are_avoided_when_cheaper_way_exists():
    costs = build_cost_grid(make_grid([".....", ".???.", "....."]), margin=0, unknown_cost=10)
    res = AStarPlanner().plan(costs, (1, 0), (1, 4))
    assert res.success and all(costs.cost[c] == 1.0 for c in res.cells)
    through = build_cost_grid(make_grid(["#####", ".???.", "#####"]), margin=0)
    assert AStarPlanner().plan(through, (1, 0), (1, 4)).success      # лише через невідоме


def test_diagonal_corner_cutting_is_forbidden():
    costs = build_cost_grid(make_grid(["#.", ".#"]), margin=0)
    assert not AStarPlanner(neighbors=8, heuristic="diagonal").plan(costs, (0, 1), (1, 0)).success


def test_registry_and_variants():
    costs = build_cost_grid(make_grid(["." * 15] * 15), margin=0)
    a = create_planner("astar", neighbors=4, heuristic="manhattan", weight=1.0).plan(costs, (0, 0), (14, 14))
    d = create_planner("dijkstra").plan(costs, (0, 0), (14, 14))
    w = create_planner("weighted_astar").plan(costs, (0, 0), (14, 14))
    assert len(a.cells) == 29 and len(d.cells) == 15 and w.success     # 4 і 8 сусідів
    assert d.expanded > w.expanded                                      # евристика зменшує пошук
    with pytest.raises(ValueError):
        create_planner("rrt")


@pytest.mark.parametrize("kw", [{"neighbors": 6}, {"heuristic": "cosine"}, {"weight": -1}])
def test_astar_invalid_params(kw):
    with pytest.raises(ValueError):
        AStarPlanner(**kw)
