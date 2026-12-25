"""Integration tests: full stack (mock sensors -> localization -> navigation -> control
-> safety arbiter -> 3-DOF vessel) in the lite simulator.

They check the PROPOSED simulation acceptance targets of the sprint brief. A pass
means the software meets the target in this simplified simulation only.
"""
import math

import numpy as np
import pytest

from riva_common.geometry import signed_distance_inside
from riva_localization.localizer import LocState
from riva_navigation.navigator import NavState
from riva_simulation import metrics as M
from riva_simulation import scenarios as S


@pytest.fixture(scope="module")
def runs():
    names = ["nav_waypoints_ideal", "control_steps", "safety_timeouts", "nav_geofence",
             "loc_gnss_dropout", "nav_return_home_low_battery", "nav_obstacle"]
    return {n: S.run(n) for n in names}


def test_five_waypoint_mission_completes_within_tolerance(runs):
    cl = runs["nav_waypoints_ideal"]
    a = cl.arrays()
    assert cl.nav_out.state == NavState.COMPLETED
    closest = M.min_distance_to_points(a, S.FIVE_WAYPOINTS)
    assert all(d <= 0.5 for d in closest), closest


def test_steady_heading_error_below_5_deg(runs):
    cl = runs["control_steps"]
    a = cl.arrays()
    sched = cl.sc.heading_schedule
    for i in range(1, len(sched)):
        t0, h, _ = sched[i]
        if math.isfinite(h):
            r = M.step_response(a["t"], a["psi"], t0, sched[i + 1][0], sched[i - 1][1], h)
            assert r["steady_state_error_deg"] < 5.0, r
            assert math.isfinite(r["settling_time_s"]), r


def test_heading_step_across_180_turns_the_short_way(runs):
    a = runs["control_steps"].arrays()
    t = a["t"]
    seg = (t >= 115.0) & (t < 140.0)      # 170 deg -> -170 deg: a 20 deg left turn
    # heading never passes through 0 deg (which would mean a 340 deg right turn)
    assert np.all(np.abs(np.degrees(a["psi"][seg])) > 150.0)


def test_neutral_after_command_timeout_and_heartbeat_loss(runs):
    a = runs["safety_timeouts"].arrays()
    t = a["t"]
    neutral = (np.abs(a["out_left"]) < 1e-9) & (np.abs(a["out_right"]) < 1e-9)

    def delay(t0, cond):
        idx = np.nonzero((t >= t0) & cond)[0]
        return t[idx[0]] - t0
    assert delay(10.0, neutral) <= 0.5 + 0.1 + 1e-6          # 0.5 s timeout + one log period
    assert delay(75.0, neutral) <= 1.0 + 0.1 + 1e-6          # 1.0 s heartbeat timeout
    assert delay(30.0, a["source"] == 2) <= 0.1 + 1e-6       # manual takes over at once
    assert delay(50.0, a["source"] == 3) <= 0.1 + 1e-6       # E-stop at once
    assert a["source"][np.searchsorted(t, 58.0)] == 3         # still latched (reset refused)


def test_no_boundary_violation_with_onshore_current(runs):
    cl = runs["nav_geofence"]
    a = cl.arrays()
    margins = [signed_distance_inside((x, y), cl.nav.fence.polygon) for x, y in zip(a["x"], a["y"])]
    assert min(margins) > 0.0
    assert any("outside the geofence" in e[1] for e in cl.events_log)   # the bad goal was rejected


def test_gnss_dropout_reports_degraded_then_recovers(runs):
    a = runs["loc_gnss_dropout"].arrays()
    t, s = a["t"], a["loc_state"]
    during = s[(t > 62.0) & (t < 90.0)]
    assert np.all(during != LocState.OK)
    assert LocState.DEGRADED in during
    after = s[(t > 100.0)]
    assert np.all(after == LocState.OK)


def test_return_home_rejected_when_energy_is_low(runs):
    cl = runs["nav_return_home_low_battery"]
    assert cl.nav.state == NavState.REJECTED and "insufficient energy" in cl.nav.reason


def test_obstacle_is_avoided(runs):
    cl = runs["nav_obstacle"]
    a = cl.arrays()
    ox, oy, r = cl.sc.obstacles_map[0]
    assert cl.nav_out.state == NavState.COMPLETED
    assert np.min(np.hypot(a["x"] - ox, a["y"] - oy)) - r > cl.nav.p.obstacles.half_beam_m


def test_runs_are_repeatable():
    a1 = S.run("nav_waypoints_realistic_gnss").arrays()
    a2 = S.run("nav_waypoints_realistic_gnss").arrays()
    for k in ("x", "y", "est_x", "out_left"):
        assert np.array_equal(a1[k], a2[k], equal_nan=True)
