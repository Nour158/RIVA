"""Unit tests for P2 navigation cores (run without ROS: python -m pytest)."""
import math

import pytest

from riva_common.geometry import point_in_polygon, signed_distance_inside
from riva_navigation.astar import OccupancyGrid, astar, line_free
from riva_navigation.coverage import lawnmower
from riva_navigation.geofence import Geofence
from riva_navigation.guidance import LosParams, WaypointManager, along_track, los_heading
from riva_navigation.navigator import GuidanceMode, Navigator, NavPose, NavState, TargetObservation
from riva_navigation.obstacles import ObstacleMonitor, ObstacleObservation
from riva_navigation.return_home import ReturnHomeParams, evaluate_return_home

POND = [(0.0, 0.0), (40.0, 0.0), (40.0, 25.0), (0.0, 25.0)]


def test_los_on_path_points_along_path():
    hdg, e = los_heading((0, 0), (10, 0), (5, 0), 3.0)
    assert hdg == pytest.approx(0.0) and e == pytest.approx(0.0)


def test_los_steers_back_to_path():
    # vessel 2 m left (north) of an eastbound path -> heading turns right (negative)
    hdg, e = los_heading((0, 0), (10, 0), (5, 2), 3.0)
    assert e == pytest.approx(2.0)
    assert hdg == pytest.approx(math.atan2(-2.0, 3.0))
    hdg, e = los_heading((0, 0), (10, 0), (5, -2), 3.0)
    assert hdg > 0


def test_los_rejects_bad_lookahead():
    with pytest.raises(ValueError):
        los_heading((0, 0), (1, 0), (0, 0), 0.0)


def test_along_track_sign():
    assert along_track((0, 0), (10, 0), (4, 1)) == pytest.approx(6.0)
    assert along_track((0, 0), (10, 0), (12, 0)) == pytest.approx(-2.0)


def test_waypoint_manager_arrival_and_finish():
    wm = WaypointManager(LosParams(tolerance_m=0.5))
    wm.load([(10, 0), (10, 10)], (0, 0))
    assert wm.step((0, 0), 0.0) is not None and wm.index == 0
    assert wm.step((9.8, 0.1), 0.0) is not None and wm.index == 1   # first reached
    assert wm.step((10.0, 9.7), math.pi / 2) is None                # second reached -> done


def test_waypoint_manager_rejects_bad_input():
    wm = WaypointManager()
    with pytest.raises(ValueError):
        wm.load([], (0, 0))
    with pytest.raises(ValueError):
        wm.load([(float("nan"), 0)], (0, 0))


def test_speed_is_reduced_for_large_heading_error():
    wm = WaypointManager(LosParams(cruise_speed_m_s=0.4, min_speed_m_s=0.08))
    wm.load([(0, 20)], (0, 0))
    g = wm.step((0, 0), yaw=-math.pi / 2)     # facing away from the waypoint
    assert g.desired_speed == pytest.approx(0.08)


def test_lawnmower_inside_area_and_spacing():
    pts = lawnmower(POND, spacing_m=2.0, margin_m=2.0)
    assert len(pts) >= 2 * 10
    for p in pts:
        assert signed_distance_inside(p, POND) >= 2.0 - 1e-6
    ys = sorted({round(p[1], 6) for p in pts})
    assert all(b - a == pytest.approx(2.0) for a, b in zip(ys, ys[1:]))


def test_lawnmower_rotated_and_invalid():
    pts = lawnmower(POND, 3.0, sweep_angle_rad=math.radians(30), margin_m=1.5)
    assert all(point_in_polygon(p, POND) for p in pts)
    with pytest.raises(ValueError):
        lawnmower(POND, 0.0)
    with pytest.raises(ValueError):
        lawnmower([(0, 0), (1, 0), (1, 1), (0, 1)], 1.0, margin_m=2.0)


def test_geofence_goal_and_prediction():
    f = Geofence(POND)
    assert f.goal_allowed((20, 12)) and not f.goal_allowed((39.5, 12)) and not f.goal_allowed((50, 12))
    c = f.check((38.5, 12), (0.4, 0.0))      # heading for the east bank
    assert c.inside and c.predicted_violation
    c = f.check((38.5, 12), (-0.4, 0.0))     # moving back inside
    assert not c.predicted_violation
    c = f.check((41.0, 12), (0.0, 0.0))
    assert not c.inside and c.margin < 0


def test_obstacle_monitor_slow_stop_blocked():
    m = ObstacleMonitor()
    assert m.assess([], 0.0).speed_limit_m_s == math.inf
    a = m.assess([ObstacleObservation(6.0, 0.0, 0.3)], 0.0)
    assert 0.0 < a.speed_limit_m_s < 0.4 and not a.stop
    assert m.assess([ObstacleObservation(5.0, math.radians(80), 0.3)], 0.0).speed_limit_m_s == math.inf
    m.assess([ObstacleObservation(2.0, 0.0, 0.3)], 1.0)
    assert m.assess([ObstacleObservation(2.0, 0.0, 0.3)], 5.0).stop
    assert m.assess([ObstacleObservation(2.0, 0.0, 0.3)], 11.5).blocked
    assert m.assess([ObstacleObservation(float("nan"), 0.0)], 12.0).speed_limit_m_s == math.inf


def test_astar_finds_path_around_obstacle_and_none_when_walled():
    grid = OccupancyGrid.from_polygon(POND, 0.5)
    grid.add_disc((20, 12.5), 3.0)
    g = grid.inflated(1.0)
    path = astar(g, (5, 12.5), (35, 12.5))
    assert path is not None and path[0] == (5, 12.5) and path[-1] == (35, 12.5)
    for a, b in zip(path, path[1:]):
        assert line_free(g, a, b)
    assert all(math.dist(p, (20, 12.5)) > 3.0 for p in path)
    wall = OccupancyGrid.from_polygon(POND, 0.5)
    for y in range(0, 26):
        wall.add_disc((20, float(y)), 0.6)
    assert astar(wall, (5, 12.5), (35, 12.5)) is None


def test_return_home_checks():
    p = ReturnHomeParams(return_speed_m_s=0.3, average_power_w=240, energy_margin=0.5, reserve_wh=30)
    ok = evaluate_return_home(p, 100.0, True, True, 0.5, True, 200.0)
    assert ok.accepted and ok.energy_needed_wh == pytest.approx(100 / 0.3 / 3600 * 240 * 1.5)
    assert not evaluate_return_home(p, 100.0, False, False, 0.5, True, 200.0).accepted
    assert not evaluate_return_home(p, 100.0, True, False, 6.0, True, 200.0).accepted
    assert not evaluate_return_home(p, 100.0, True, True, 0.5, False, 200.0).accepted
    low = evaluate_return_home(p, 100.0, True, True, 0.5, True, 40.0)
    assert not low.accepted and "insufficient energy" in low.reason


def _pose(x, y, yaw=0.0, **kw):
    return NavPose(x, y, yaw, **kw)


def test_navigator_rejects_goal_outside_fence():
    nav = Navigator(POND)
    assert not nav.start_waypoints([(10, 10), (45, 10)], (5, 5))
    assert nav.state == NavState.REJECTED and "outside" in nav.reason


def test_navigator_manual_pause_and_resume():
    nav = Navigator(POND)
    assert nav.start_waypoints([(20, 10), (30, 10)], (5, 10))
    out = nav.step(0.0, _pose(5, 10), manual_active=True)
    assert out.state == NavState.MANUAL and out.mode == GuidanceMode.IDLE
    out = nav.step(0.1, _pose(5, 10))
    assert out.state == NavState.NAVIGATING and out.mode == GuidanceMode.HEADING


def test_navigator_localization_hold_and_degraded_speed():
    nav = Navigator(POND)
    nav.start_waypoints([(30, 10)], (5, 10))
    assert nav.step(0.0, _pose(5, 10, valid=False)).state == NavState.LOCALIZATION_HOLD
    full = nav.step(0.1, _pose(5, 10)).desired_speed
    degraded = nav.step(0.2, _pose(5, 10, ok=False, position_std=2.0)).desired_speed
    assert degraded <= 0.5 * full + 1e-9


def test_navigator_geofence_stop_near_bank():
    nav = Navigator(POND)
    nav.start_waypoints([(37.9, 20)], (37.0, 12))
    # being carried east at 0.6 m/s: the predicted position crosses the keep-in margin,
    # and the heading to the (valid) waypoint does not point back inside
    out = nav.step(0.0, _pose(37.0, 12, math.pi / 2, vx=0.6))
    assert out.state == NavState.GEOFENCE_STOP and out.mode == GuidanceMode.HOLD


def test_navigator_target_approach_lost_then_resume():
    nav = Navigator(POND)
    nav.start_coverage((5, 5))
    nav.step(0.0, _pose(5, 5))
    nav.approach_target()
    nav.update_target(TargetObservation(0.0, math.radians(20), 5.0, 0.9))
    out = nav.step(0.1, _pose(5, 5, 0.0))
    assert out.state == NavState.APPROACH_TARGET and out.desired_heading == pytest.approx(math.radians(20))
    out = nav.step(2.0, _pose(5, 5, 0.0))
    assert out.state == NavState.TARGET_LOST
    out = nav.step(11.0, _pose(5, 5, 0.0))
    assert nav.task_state == NavState.COVERAGE


def test_navigator_rth_rejected_when_energy_low():
    nav = Navigator(POND)
    nav.step(0.0, _pose(5, 5))              # home set here
    assert not nav.request_return_home(_pose(35, 20), propulsion_ok=True, battery_wh=10.0)
    assert nav.state == NavState.REJECTED and "insufficient energy" in nav.reason
    assert nav.request_return_home(_pose(35, 20), propulsion_ok=True, battery_wh=300.0)
    assert nav.state == NavState.RETURN_HOME


def test_navigator_cancel():
    nav = Navigator(POND)
    nav.start_waypoints([(20, 10)], (5, 10))
    nav.cancel()
    out = nav.step(0.0, _pose(5, 10))
    assert out.state == NavState.CANCELLED and out.mode == GuidanceMode.IDLE
