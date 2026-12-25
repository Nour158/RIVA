"""Deterministic scenario library for the lite simulator.

Each builder returns (Scenario, setup) where ``setup(cl)`` issues the
initial requests (waypoints, coverage, ...). Seeds are fixed so every run
of the same code gives the same numbers.
"""
from __future__ import annotations

import math
from typing import Callable

from riva_navigation.navigator import NavigatorParams
from riva_navigation.guidance import LosParams
from riva_simulation.closed_loop import ClosedLoop, Scenario, TimedEvent
from riva_simulation.sensors import GnssMockParams, ImuMockParams
from riva_simulation.vessel import CurrentModel, VesselState

Setup = Callable[[ClosedLoop], None]
FIVE_WAYPOINTS = [(10.0, 0.0), (20.0, 10.0), (30.0, 0.0), (20.0, -8.0), (10.0, 10.0)]
POND = [(-5.0, -15.0), (40.0, -15.0), (40.0, 20.0), (-5.0, 20.0)]
IDEAL_GNSS = GnssMockParams(sigma_m=0.05, bias_sigma_m=0.0)
IDEAL_IMU = ImuMockParams(yaw_sigma_rad=0.005, yaw_bias_sigma_rad=0.0, gyro_bias_rad_s=0.0)


def _none(cl: ClosedLoop) -> None:
    pass


# ------------------------------------------------------------- control (P3)
def control_steps() -> tuple[Scenario, Setup]:
    """Heading steps: left 90, right 90, across +-180, then stop."""
    d = math.radians
    sched = [(0.0, 0.0, 0.3), (20.0, d(90), 0.3), (50.0, 0.0, 0.3), (80.0, d(170), 0.3),
             (115.0, d(-170), 0.3), (140.0, math.nan, 0.0)]
    return Scenario("control_steps", 170.0, seed=11, use_navigator=False, heading_schedule=sched,
                    gnss=IDEAL_GNSS, imu=IDEAL_IMU, geofence=[(-200, -200), (200, -200), (200, 200), (-200, 200)],
                    stop_when_nav_done=False), _none


def control_disturbance() -> tuple[Scenario, Setup]:
    """Heading hold with a 2.4 N m yaw-moment pulse (15 s) and a 0.1 m/s cross current.

    2.4 N m ~ one fully blocked wing (about 4.8 N drag, Rev G) acting about 0.5 m off the centreline.
    """
    def on(cl: ClosedLoop) -> None:
        cl.vessel.ext_yaw_moment = 2.4

    def off(cl: ClosedLoop) -> None:
        cl.vessel.ext_yaw_moment = 0.0
    sc = Scenario("control_disturbance", 70.0, seed=12, use_navigator=False,
                  heading_schedule=[(0.0, 0.0, 0.3)], current=CurrentModel(0.0, 0.1),
                  events=[TimedEvent(20.0, on, "yaw disturbance ON 2.4 N m (one blocked wing)"),
                          TimedEvent(35.0, off, "yaw disturbance OFF")],
                  geofence=[(-200, -200), (200, -200), (200, 200), (-200, 200)], stop_when_nav_done=False)
    return sc, _none


def control_saturation() -> tuple[Scenario, Setup]:
    """Maximum speed plus a 180 deg reversal: output and mixer saturate."""
    sched = [(0.0, 0.0, 0.5), (15.0, math.radians(179.0), 0.5), (60.0, math.nan, 0.0)]
    return Scenario("control_saturation", 75.0, seed=13, use_navigator=False, heading_schedule=sched,
                    gnss=IDEAL_GNSS, imu=IDEAL_IMU, geofence=[(-200, -200), (200, -200), (200, 200), (-200, 200)],
                    stop_when_nav_done=False), _none


def safety_timeouts() -> tuple[Scenario, Setup]:
    """Lost command (controller silent), lost heartbeat, manual override, software E-stop."""
    def ctrl_off(cl):
        cl.ctrl_enabled = False

    def ctrl_on(cl):
        cl.ctrl_enabled = True

    def manual_on(cl):
        cl.manual = (0.2, 0.6)

    def manual_off(cl):
        cl.manual = None

    def estop(cl):
        cl.arb.trigger_estop("operator software E-stop")

    def reset(cl):
        ok, why = cl.arb.reset_estop(cl.t)
        cl.note(f"E-stop reset: {why}")

    def hb_off(cl):
        cl.sc.heartbeat_until_s = cl.t

    sc = Scenario("safety_timeouts", 100.0, seed=14, use_navigator=False,
                  heading_schedule=[(0.0, 0.0, 0.3)], gnss=IDEAL_GNSS, imu=IDEAL_IMU,
                  geofence=[(-200, -200), (200, -200), (200, 200), (-200, 200)], stop_when_nav_done=False,
                  events=[TimedEvent(10.0, ctrl_off, "controller stops publishing (lost command)"),
                          TimedEvent(20.0, ctrl_on, "controller resumes"),
                          TimedEvent(30.0, manual_on, "manual override ON (turn left)"),
                          TimedEvent(40.0, manual_off, "manual override OFF"),
                          TimedEvent(50.0, estop, "software E-stop"),
                          TimedEvent(55.0, reset, "E-stop reset attempt while auto still commands"),
                          TimedEvent(60.0, ctrl_off, "controller idle for reset"),
                          TimedEvent(61.0, reset, "E-stop reset attempt with inputs stale"),
                          TimedEvent(62.0, ctrl_on, "controller resumes"),
                          TimedEvent(75.0, hb_off, "supervisor heartbeat stops")])
    return sc, _none


# ---------------------------------------------------------- navigation (P2)
def nav_five_waypoints(realistic: bool) -> tuple[Scenario, Setup]:
    name = "nav_waypoints_realistic_gnss" if realistic else "nav_waypoints_ideal"
    los = LosParams(tolerance_m=2.0 if realistic else 0.5)
    sc = Scenario(name, 300.0, seed=21, geofence=POND, navigator=NavigatorParams(los=los),
                  gnss=GnssMockParams() if realistic else IDEAL_GNSS,
                  imu=ImuMockParams() if realistic else IDEAL_IMU)
    return sc, lambda cl: cl.nav.start_waypoints(FIVE_WAYPOINTS, (0.0, 0.0))


def nav_coverage() -> tuple[Scenario, Setup]:
    area = [(0.0, -10.0), (24.0, -10.0), (24.0, 4.0), (0.0, 4.0)]
    sc = Scenario("nav_coverage", 900.0, seed=22, geofence=POND, gnss=IDEAL_GNSS, imu=IDEAL_IMU,
                  current=CurrentModel(0.05, 0.0), start=VesselState(x=1.0, y=-12.0),
                  navigator=NavigatorParams(los=LosParams(tolerance_m=0.8, lookahead_m=2.5)))
    return sc, lambda cl: cl.nav.start_coverage((1.0, -12.0), area=area, spacing_m=2.5)


def nav_geofence() -> tuple[Scenario, Setup]:
    """A goal outside is rejected; a legal goal near the bank with an onshore current."""
    def setup(cl: ClosedLoop) -> None:
        ok = cl.nav.start_waypoints([(20.0, 0.0), (45.0, 0.0)], (0.0, 0.0))
        cl.note(f"goal with a point outside the fence accepted={ok}: {cl.nav.reason}")
        cl.nav.start_waypoints([(20.0, 0.0), (37.8, 0.0), (37.8, 15.0)], (0.0, 0.0))
    sc = Scenario("nav_geofence", 220.0, seed=23, geofence=POND, current=CurrentModel(0.12, 0.0),
                  gnss=GnssMockParams(sigma_m=0.3, bias_sigma_m=0.1), imu=ImuMockParams(),
                  navigator=NavigatorParams(los=LosParams(tolerance_m=1.0)))
    return sc, setup


def nav_obstacle() -> tuple[Scenario, Setup]:
    sc = Scenario("nav_obstacle", 300.0, seed=24, geofence=POND, gnss=IDEAL_GNSS, imu=IDEAL_IMU,
                  obstacles_map=[(18.0, 0.0, 1.0)],
                  navigator=NavigatorParams(los=LosParams(tolerance_m=0.8)))
    return sc, lambda cl: cl.nav.start_waypoints([(32.0, 0.0)], (0.0, 0.0))


def nav_return_home(battery_wh: float, name: str) -> tuple[Scenario, Setup]:
    def rth(cl: ClosedLoop) -> None:
        ok = cl.nav.request_return_home(cl.pose(), propulsion_ok=True, battery_wh=cl.battery_wh)
        cl.note(f"return-to-home accepted={ok}: {cl.nav.reason}")
    sc = Scenario(name, 260.0, seed=25, geofence=POND, gnss=GnssMockParams(), imu=ImuMockParams(),
                  battery_wh=battery_wh, events=[TimedEvent(90.0, rth, "return-to-home requested")],
                  navigator=NavigatorParams(los=LosParams(tolerance_m=2.0)))
    return sc, lambda cl: cl.nav.start_waypoints([(30.0, 0.0), (30.0, 15.0)], (0.0, 0.0))


def nav_target() -> tuple[Scenario, Setup]:
    def approach(cl: ClosedLoop) -> None:
        cl.nav.approach_target()
    sc = Scenario("nav_target_approach", 200.0, seed=26, geofence=POND, gnss=IDEAL_GNSS, imu=IDEAL_IMU,
                  target_map=(22.0, 4.0), target_visible=[(25.0, 45.0)],
                  events=[TimedEvent(26.0, approach, "vision target detected: approach")],
                  navigator=NavigatorParams(los=LosParams(tolerance_m=1.0)))
    return sc, lambda cl: cl.nav.start_waypoints([(30.0, 0.0), (30.0, 12.0)], (0.0, 0.0))


# -------------------------------------------------------- localization (P1)
def loc_dropout() -> tuple[Scenario, Setup]:
    g = GnssMockParams(dropouts=[(60.0, 90.0)], outliers=[(40.0, 25.0, -20.0)], jump_at_s=None)
    sc = Scenario("loc_gnss_dropout", 200.0, seed=31, geofence=POND, gnss=g, imu=ImuMockParams(),
                  navigator=NavigatorParams(los=LosParams(tolerance_m=2.0)), stop_when_nav_done=False)
    return sc, lambda cl: cl.nav.start_waypoints(FIVE_WAYPOINTS, (0.0, 0.0))


def loc_imu_failure() -> tuple[Scenario, Setup]:
    sc = Scenario("loc_imu_failure", 90.0, seed=32, geofence=POND, gnss=GnssMockParams(),
                  imu=ImuMockParams(failure_at_s=40.0), stop_when_nav_done=False)
    return sc, lambda cl: cl.nav.start_waypoints(FIVE_WAYPOINTS, (0.0, 0.0))


ALL = {
    "control_steps": control_steps,
    "control_disturbance": control_disturbance,
    "control_saturation": control_saturation,
    "safety_timeouts": safety_timeouts,
    "nav_waypoints_ideal": lambda: nav_five_waypoints(False),
    "nav_waypoints_realistic_gnss": lambda: nav_five_waypoints(True),
    "nav_coverage": nav_coverage,
    "nav_geofence": nav_geofence,
    "nav_obstacle": nav_obstacle,
    "nav_return_home_ok": lambda: nav_return_home(300.0, "nav_return_home_ok"),
    "nav_return_home_low_battery": lambda: nav_return_home(15.0, "nav_return_home_low_battery"),
    "nav_target_approach": nav_target,
    "loc_gnss_dropout": loc_dropout,
    "loc_imu_failure": loc_imu_failure,
}


def run(name: str) -> ClosedLoop:
    sc, setup = ALL[name]()
    cl = ClosedLoop(sc)
    setup(cl)
    return cl.run()
