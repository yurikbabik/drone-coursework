import math

import pytest

from cw32_core import geometry as g
from cw32_core.route import load_route, parse_route


def test_offsets_to_targets_formula_3_4():
    assert g.offsets_to_targets((1.0, 2.0), [(5.8, 0.8), (-1.0, -2.0)]) == [(-4.8, 1.2), (2.0, 4.0)]


def test_waypoint_reached_inside_on_border_and_outside():
    assert g.is_waypoint_reached((0.1, 0.0), (0.0, 0.0), 0.2)
    assert g.is_waypoint_reached((0.2, 0.0), (0.0, 0.0), 0.2)       # рівно на межі
    assert not g.is_waypoint_reached((0.3, 0.0), (0.0, 0.0), 0.2)


@pytest.mark.parametrize("tol", [0.0, -0.1])
def test_waypoint_reached_rejects_bad_tolerance(tol):
    with pytest.raises(ValueError):
        g.is_waypoint_reached((0, 0), (0, 0), tol)


def test_path_length_and_turns():
    pts = [(0, 0), (1, 0), (2, 0), (2, 1), (3, 2)]
    assert g.path_length(pts) == pytest.approx(3 + math.sqrt(2))
    assert g.count_turns(pts) == 2          # (2,0) і (2,1); (1,0) — пряма
    assert g.count_turns([(0, 0), (1, 0)]) == 0
    assert g.path_length([(0, 0)]) == 0


def test_yaw_and_world_to_body():
    yaw = g.yaw_from_quaternion(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert yaw == pytest.approx(math.pi / 2)
    bx, by = g.world_to_body(0.0, 1.0, yaw)   # рух на північ при курсі на північ — уперед
    assert (bx, by) == pytest.approx((1.0, 0.0))


def test_point_segment_distance_and_point_at_distance():
    assert g.point_segment_distance((1, 1), (0, 0), (2, 0)) == pytest.approx(1)
    assert g.point_segment_distance((3, 0), (0, 0), (2, 0)) == pytest.approx(1)  # за кінцем
    assert g.point_segment_distance((1, 1), (0, 0), (0, 0)) == pytest.approx(math.sqrt(2))
    pts = [(0, 0), (2, 0), (2, 2)]
    assert g.point_at_distance(pts, 3.0) == pytest.approx((2, 1))
    assert g.point_at_distance(pts, 100) == (2, 2)


def test_parse_route_ok(tmp_path):
    f = tmp_path / "r.yaml"
    f.write_text("waypoints_offset:\n- [1, 2]\n- [3, 4]\n- [5, 6]\n- ['7', 8]\n")
    assert load_route(str(f)) == [(1, 2), (3, 4), (5, 6), (7.0, 8.0)]


def test_real_route_file_is_valid():
    assert len(load_route("config/routes/R04_v32.yaml")) == 5


@pytest.mark.parametrize("data", [
    None, {}, {"waypoints_offset": "x"},
    {"waypoints_offset": [[1, 2]] * 3},                      # менше 4 точок
    {"waypoints_offset": [[1, 2]] * 3 + [[1, 2, 3]]},        # не пара
    {"waypoints_offset": [[1, 2]] * 3 + [["a", 2]]},         # не число
])
def test_parse_route_errors(data):
    with pytest.raises(ValueError):
        parse_route(data)


def test_frame_transforms():
    pose = (1.0, 2.0, math.pi / 2)                       # кадр повернутий на 90° і зсунутий
    assert g.transform_point(pose, (1.0, 0.0)) == pytest.approx((1.0, 3.0))
    back = g.transform_point(g.inverse(pose), (1.0, 3.0))
    assert back == pytest.approx((1.0, 0.0))             # inverse справді обертає
    assert g.compose(pose, (1.0, 0.0, 0.5)) == pytest.approx((1.0, 3.0, math.pi / 2 + 0.5))
    assert g.compose(pose, g.inverse(pose)) == pytest.approx((0.0, 0.0, 0.0))


def test_remaining_path_drops_passed_part():
    path = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    assert g.remaining_path(path, (4.1, 1.0)) == [(4.1, 1.0), (4.0, 4.0), (0.0, 4.0)]  # на 2-му відрізку
    assert g.remaining_path(path, (1.0, 0.1)) == [(1.0, 0.1), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    assert g.remaining_path([(1.0, 1.0)], (0.0, 0.0)) == [(0.0, 0.0)]
