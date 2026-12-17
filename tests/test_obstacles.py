import os
import random

import pytest

from cw32_core.obstacles import Box, check_obstacle, choose_dynamic, load_walls, rasterize
from cw32_core.pipeline import PlanningConfig
from cw32_core.planners import AStarPlanner

CFG = PlanningConfig(safety_margin=0.6)
REAL_MAZE = os.path.expanduser("~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf")


def test_box_signed_distance():
    b = Box(0, 0, 0, 1, 0.5)
    assert b.signed_distance(0, 0) == pytest.approx(-0.5)
    assert b.signed_distance(2, 0) == pytest.approx(1)
    assert b.signed_distance(2, 1.5) == pytest.approx(2 ** 0.5)


def test_load_walls_with_rotations(maze_sdf):
    walls = load_walls(maze_sdf)
    assert len(walls) == 5                                    # visual не враховується
    middle = walls[-1]
    assert (middle.cx, middle.cy) == pytest.approx((0, -1.25))   # поворот 90° ланки
    with pytest.raises(ValueError):
        load_walls(maze_sdf, model="none")


def test_rasterize_marks_walls():
    grid = rasterize([Box(0, 0, 0, 0.5, 0.5)], resolution=0.1, pad=0.5)
    assert grid.data[grid.world_to_cell(0, 0)] == 100 and grid.data[grid.world_to_cell(0.8, 0)] == 0


@pytest.mark.parametrize("xy,reason", [
    ((0.0, -1.0), "на стіні"),
    ((-2.0, -2.5), "на дроні"),
    ((2.0, -2.5), "у цільовій точці"),
    ((0.0, 2.7), "немає обходу з безпечним відступом"),      # закриває єдиний прохід
])
def test_check_obstacle_rejects(maze_sdf, xy, reason):
    walls = load_walls(maze_sdf)
    assert check_obstacle(*xy, 0.5, walls, (-2.0, -3.0), [(2.0, -3.0)], AStarPlanner(), CFG) == reason


def test_check_obstacle_accepts_and_dynamic_choice_is_reproducible(maze_sdf):
    walls = load_walls(maze_sdf)
    assert check_obstacle(-2.5, 0.0, 0.5, walls, (-2.0, -3.0), [(2.0, -3.0)], AStarPlanner(), CFG) == ""
    path = [(-2.0, -3.0), (-2.0, 2.7), (2.0, 2.7), (2.0, -3.0)]
    args = (path, (-2.0, -3.0), [(2.0, -3.0)], walls, 0.5, AStarPlanner(), CFG)
    a = choose_dynamic(random.Random(5), *args)
    assert a is not None and a == choose_dynamic(random.Random(5), *args)   # той самий seed
    assert choose_dynamic(random.Random(5), [(0, 0), (1, 0)], *args[1:]) is None  # шлях закороткий


@pytest.mark.skipif(not os.path.exists(REAL_MAZE), reason="немає світу maze з ~/ardu_ws")
def test_real_maze_has_14_walls():
    assert len(load_walls(REAL_MAZE)) == 14
