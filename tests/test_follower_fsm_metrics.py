import math

import pytest

from cw32_core.follower import FollowerConfig, PathTracker, obstacle_ahead, scan_points
from cw32_core.metrics import MissionMetrics
from cw32_core.mission_fsm import MissionFSM, S


def test_tracker_speed_limits_and_slowdown():
    cfg = FollowerConfig()
    tr = PathTracker([(0, 0), (10, 0)], cfg)
    vx, vy, rem = tr.update((0, 0))
    assert (vx, vy, rem) == pytest.approx((0.8, 0, 10))          # не більше 0,8 м/с
    vx, _, rem = tr.update((9.5, 0))
    assert vx == pytest.approx(0.4) and rem == pytest.approx(0.5)  # гальмує біля цілі
    vx, _, _ = tr.update((9.99, 0))
    assert vx == pytest.approx(0.1)                               # не нижче min_speed
    assert tr.update((10, 0))[:2] == (0.0, 0.0)


def test_tracker_switches_vertices_and_slows_at_corner():
    tr = PathTracker([(0, 0), (2, 0), (2, 5)], FollowerConfig())
    vx, vy, _ = tr.update((1.5, 0))
    assert tr.index == 1 and math.hypot(vx, vy) == pytest.approx(0.4)   # поворот попереду
    vx, vy, _ = tr.update((1.9, 0))
    assert tr.index == 2 and vy > 0


@pytest.mark.parametrize("points,cfg", [
    ([(0, 0)], FollowerConfig()),
    ([(0, 0), (1, 0)], FollowerConfig(min_speed=0)),
    ([(0, 0), (1, 0)], FollowerConfig(corner_speed=2.0)),
])
def test_tracker_invalid(points, cfg):
    with pytest.raises(ValueError):
        PathTracker(points, cfg)


def test_scan_points_and_obstacle_ahead():
    pts = scan_points((0, 0), math.pi / 2, [1.0, float("inf"), 0.01, 2.0], -math.pi / 2, math.pi / 2, 0.08, 10.0)
    assert len(pts) == 2 and pts[0] == pytest.approx((1, 0))
    assert obstacle_ahead((0, 0), [(5, 0)], [(1.0, 0.1), (3.0, 2.0)], 0.4, 2.0) == pytest.approx(math.hypot(1, 0.1))
    assert obstacle_ahead((0, 0), [(5, 0)], [(3.0, 0.0)], 0.4, 2.0) is None   # далі lookahead
    assert obstacle_ahead((0, 0), [(5, 0)], [], 0.4, 2.0) is None


def test_fsm_full_mission_path():
    fsm = MissionFSM()
    for ev, st in [("ready", S.ARMING), ("armed", S.TAKEOFF), ("altitude_reached", S.SELECT_WAYPOINT),
                   ("next", S.PLANNING), ("path_found", S.FOLLOWING), ("blocked", S.HOLD_BLOCKED),
                   ("stopped", S.PLANNING), ("path_found", S.FOLLOWING), ("reached", S.WAYPOINT_REACHED),
                   ("done", S.SELECT_WAYPOINT), ("no_more", S.LANDING), ("landed", S.COMPLETED)]:
        assert fsm.handle(ev) and fsm.state == st
    assert fsm.terminal and not fsm.handle("critical")


def test_fsm_hover_test_and_ignored_events():
    fsm = MissionFSM()
    assert not fsm.handle("landed") and fsm.state == S.CHECK_READINESS
    assert not fsm.handle("critical")                 # на землі аварійна посадка не потрібна
    for ev in ("ready", "armed", "hover_test", "done", "landed"):
        fsm.handle(ev)
    assert fsm.state == S.COMPLETED


@pytest.mark.parametrize("events,final", [
    (["timeout"], S.FAILED_ON_GROUND),
    (["ready", "failed"], S.FAILED_ON_GROUND),
    (["ready", "disarmed"], S.FAILED_ON_GROUND),
    (["ready", "armed", "timeout", "landed"], S.ABORTED),
    (["ready", "armed", "altitude_reached", "next", "timeout", "landed"], S.ABORTED),
    (["ready", "armed", "altitude_reached", "next", "path_found", "critical", "landed"], S.ABORTED),
    (["ready", "armed", "altitude_reached", "next", "path_found", "blocked", "too_many_replans"], S.EMERGENCY_LANDING),
    (["ready", "armed", "altitude_reached", "disarmed"], S.ABORTED),
])
def test_fsm_failures(events, final):
    fsm = MissionFSM()
    for ev in events:
        fsm.handle(ev)
    assert fsm.state == final


def test_metrics_summary():
    m = MissionMetrics("waypoint_tolerance", 0.2)
    m.on_state(1.0, "CHECK_READINESS")
    m.on_odometry((0, 0), airborne=False)
    m.on_odometry((3, 4), airborne=True)
    m.on_odometry((3, 4.5), airborne=True)
    m.on_scan([0.05, 0.9, float("inf")], 0.08, 10)
    m.on_scan([1.5], 0.08, 10)
    m.on_scan([], 0.08, 10)
    m.on_drift(0.05)
    m.on_drift(0.02)
    m.on_state(2.0, "TAKEOFF")
    stats = {"plan_time_ms": 10, "expanded_cells": 100, "planned_length_m": 5, "straight_moves": 50,
             "diagonal_moves": 0, "turns": 2}
    m.on_plan(0, stats)
    m.on_plan(0, dict(stats, plan_time_ms=30, expanded_cells=40))   # перебудова
    m.on_plan(1, dict(stats, expanded_cells=7))
    m.on_waypoint(0, (0, 0), (0.1, 0))
    m.on_state(12.5, "COMPLETED")
    s = m.summary()
    assert s["travelled_m"] == pytest.approx(5.5) and s["min_distance_m"] == 0.9
    assert s["replans"] == 1 and s["expanded_cells"] == 107 and s["expanded_cells_all_plans"] == 147
    assert s["plan_time_ms_total"] == 50 and s["plan_time_ms_max"] == 30
    assert s["planned_length_m"] == 10 and s["turns"] == 4 and s["mission_time_s"] == 10.5
    assert s["waypoint_errors_m"] == {"0": pytest.approx(0.1)} and s["success"]
    assert s["max_slam_drift_m"] == 0.05


def test_metrics_empty_mission():
    s = MissionMetrics("x", 1).summary()
    assert s["mission_time_s"] is None and s["min_distance_m"] is None and not s["success"]
