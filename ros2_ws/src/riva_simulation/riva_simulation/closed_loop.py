"""Closed-loop runner for the lite simulator.

Wires exactly the same core classes the ROS nodes use:

  Vessel (100 Hz) -> MockGnss / MockImu -> Localizer -> Navigator (10 Hz)
      -> MotionController (20 Hz) -> SafetyArbiter (50 Hz) -> Vessel

Ground truth is used only (a) to generate sensor readings, obstacle and
vision observations, and (b) for evaluation in the log. It never enters
the localizer, navigator or controller directly.

Everything is deterministic for a given ``seed``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from riva_common.angles import angle_difference
from riva_control.motion_controller import ControlInput, ControlMode, ControllerParams, MotionController
from riva_control.safety_arbiter import ArbiterParams, MotorRequestIn, SafetyArbiter
from riva_localization.localizer import Localizer, LocalizerParams, LocState
from riva_localization.sensor_checks import GnssSample, ImuSample
from riva_navigation.navigator import (GuidanceMode, Navigator, NavigatorParams, NavPose, NavState,
                                       TargetObservation)
from riva_navigation.obstacles import ObstacleObservation
from riva_simulation.sensors import GnssMockParams, ImuMockParams, MockGnss, MockImu
from riva_simulation.vessel import CurrentModel, Vessel, VesselParams, VesselState

SIM_DT = 0.01
NAV_PERIOD = 0.1
CTRL_PERIOD = 0.05
ARB_PERIOD = 0.02
LOG_PERIOD = 0.1


@dataclass
class TimedEvent:
    t: float
    action: Callable[["ClosedLoop"], None]
    label: str


@dataclass
class Scenario:
    name: str
    duration_s: float
    seed: int = 1
    start: VesselState = field(default_factory=VesselState)
    geofence: list[tuple[float, float]] = field(default_factory=lambda: [(-10, -15), (60, -15), (60, 35), (-10, 35)])
    vessel: VesselParams = field(default_factory=VesselParams)
    current: CurrentModel = field(default_factory=CurrentModel)
    gnss: GnssMockParams = field(default_factory=GnssMockParams)
    imu: ImuMockParams = field(default_factory=ImuMockParams)
    localizer: LocalizerParams = field(default_factory=LocalizerParams)
    navigator: NavigatorParams = field(default_factory=NavigatorParams)
    controller: ControllerParams = field(default_factory=ControllerParams)
    arbiter: ArbiterParams = field(default_factory=ArbiterParams)
    use_navigator: bool = True
    heading_schedule: list[tuple[float, float, float]] | None = None   # (t, heading, speed) direct control tests
    obstacles_map: list[tuple[float, float, float]] = field(default_factory=list)   # (x, y, radius)
    obstacle_sensor_range_m: float = 15.0
    obstacle_sensor_fov_rad: float = math.radians(60)
    target_map: tuple[float, float] | None = None
    target_visible: list[tuple[float, float]] = field(default_factory=list)       # windows where vision sees it
    events: list[TimedEvent] = field(default_factory=list)
    heartbeat_until_s: float = math.inf
    battery_wh: float = 348.0             # usable energy (Rev G calc, ESTIMATE)
    hotel_power_w: float = 40.0           # electronics, ESTIMATE
    stop_when_nav_done: bool = True


class ClosedLoop:
    def __init__(self, sc: Scenario) -> None:
        self.sc = sc
        self.vessel = Vessel(sc.vessel, sc.current, VesselState(**vars(sc.start)))
        self.gnss = MockGnss(sc.gnss, sc.seed)
        self.imu = MockImu(sc.imu, sc.seed)
        self.loc = Localizer(sc.localizer)
        self.nav = Navigator(sc.geofence, sc.navigator)
        self.ctrl = MotionController(sc.controller)
        self.arb = SafetyArbiter(sc.arbiter)
        self.rng = np.random.default_rng(sc.seed + 7)
        self.t = 0.0
        self.manual: tuple[float, float] | None = None     # (left, right) while held
        self.ctrl_enabled = True
        self.battery_wh = sc.battery_wh
        self.events_log: list[tuple[float, str]] = []
        self.log: dict[str, list] = {k: [] for k in (
            "t", "x", "y", "psi", "u", "v", "r", "est_x", "est_y", "est_psi", "pos_std", "hdg_std",
            "loc_state", "nav_state", "guid_mode", "des_heading", "des_speed", "ctrl_valid",
            "req_left", "req_right", "out_left", "out_right", "source", "thrust_l", "thrust_r",
            "wp_index", "nearest_obstacle", "boundary_margin", "battery_wh", "heading_error")}
        self.est = None
        self.nav_out = None
        self.ctrl_out = None
        self.arb_out = None
        self._sched_idx = 0
        self._done_since: float | None = None

    # ----------------------------------------------------------- helpers
    def note(self, text: str) -> None:
        self.events_log.append((round(self.t, 2), text))

    def pose(self) -> NavPose:
        e = self.est
        return NavPose(e.x, e.y, e.yaw, e.vx, e.vy, e.valid, e.state == LocState.OK, e.position_std)

    def _observe_obstacles(self) -> list[ObstacleObservation]:
        st = self.vessel.s
        out = []
        for ox, oy, rad in self.sc.obstacles_map:
            dx, dy = ox - st.x, oy - st.y
            rng = math.hypot(dx, dy)
            brg = angle_difference(math.atan2(dy, dx), st.psi)
            if rng - rad <= self.sc.obstacle_sensor_range_m and abs(brg) <= self.sc.obstacle_sensor_fov_rad:
                out.append(ObstacleObservation(rng + 0.1 * self.rng.standard_normal(),
                                               brg + 0.02 * self.rng.standard_normal(), rad))
        return out

    def _observe_target(self) -> TargetObservation | None:
        if self.sc.target_map is None or not any(a <= self.t < b for a, b in self.sc.target_visible):
            return None
        st = self.vessel.s
        dx, dy = self.sc.target_map[0] - st.x, self.sc.target_map[1] - st.y
        brg = angle_difference(math.atan2(dy, dx), st.psi)
        if abs(brg) > math.radians(22.6):       # C270 half horizontal FOV
            return None
        return TargetObservation(self.t, brg + 0.03 * self.rng.standard_normal(),
                                 math.hypot(dx, dy) + 0.2 * self.rng.standard_normal(), 0.9)

    # -------------------------------------------------------------- loop
    def run(self) -> "ClosedLoop":
        sc = self.sc
        events = sorted(sc.events, key=lambda e: e.t)
        ei = 0
        n_steps = int(round(sc.duration_s / SIM_DT))
        for k in range(n_steps + 1):
            self.t = t = k * SIM_DT
            st = self.vessel.s
            while ei < len(events) and events[ei].t <= t + 1e-9:
                events[ei].action(self)
                self.note(events[ei].label)
                ei += 1
            # sensors -> localizer
            vx, vy = self.vessel.velocity_map()
            g = self.gnss.sample(t, st.x, st.y, vx, vy)
            if g is not None:
                self.loc.process_gnss(GnssSample(g.stamp, g.east, g.north, g.status, g.var,
                                                 g.vel_east, g.vel_north, g.vel_var), t)
            im = self.imu.sample(t, st.psi, st.r)
            if im is not None:
                self.loc.process_imu(ImuSample(im.stamp, im.yaw, im.yaw_var, im.gyro_z), t)
                self.ctrl.set_gyro(im.gyro_z, t)
            if t < sc.heartbeat_until_s:
                self.arb.on_heartbeat(t)
            # navigation 10 Hz
            if k % int(round(NAV_PERIOD / SIM_DT)) == 0:
                self.est = self.loc.estimate(t)
                if self.est.valid or self.est.state == LocState.LOST:
                    self.ctrl.set_yaw(self.est.yaw, t) if self.est.valid else None
                if sc.use_navigator:
                    self.nav.update_target(self._observe_target())
                    self.nav_out = self.nav.step(t, self.pose(), self._observe_obstacles(),
                                                 manual_active=self.manual is not None)
                    o = self.nav_out
                    if self.ctrl_enabled:
                        mode = {GuidanceMode.HEADING: ControlMode.HEADING, GuidanceMode.HOLD: ControlMode.HOLD,
                                GuidanceMode.IDLE: ControlMode.NEUTRAL}[o.mode]
                        self.ctrl.set_command(ControlInput(t, mode, o.desired_heading if mode == ControlMode.HEADING
                                                           else math.nan, o.desired_speed))
                elif sc.heading_schedule and self.ctrl_enabled:
                    sched = [s for s in sc.heading_schedule if s[0] <= t + 1e-9]
                    if sched:
                        _, h, v = sched[-1]
                        if math.isnan(h):
                            self.ctrl.set_command(ControlInput(t, ControlMode.HOLD))
                        else:
                            self.ctrl.set_command(ControlInput(t, ControlMode.HEADING, h, v))
            # control 20 Hz
            if k % int(round(CTRL_PERIOD / SIM_DT)) == 0:
                self.ctrl_out = self.ctrl.step(t)
                if self.ctrl_enabled:
                    c = self.ctrl_out
                    self.arb.on_auto(MotorRequestIn(t, c.valid, c.left, c.right))
                if self.manual is not None:
                    self.arb.on_manual(MotorRequestIn(t, True, *self.manual))
            # arbiter 50 Hz
            if k % int(round(ARB_PERIOD / SIM_DT)) == 0 or self.arb_out is None:
                self.arb_out = self.arb.step(t)
            a = self.arb_out
            # energy (propulsion from the TRUE thrust, crude ESTIMATE: 12 A at 15.7 N, 12.8 V)
            p_prop = sum(12.8 * 12.0 * (abs(th) / 15.7) ** 1.5 for th in (st.thrust_l, st.thrust_r))
            self.battery_wh -= (p_prop + sc.hotel_power_w) * SIM_DT / 3600.0
            if k % int(round(LOG_PERIOD / SIM_DT)) == 0:
                self._log(t)
            if sc.stop_when_nav_done and sc.use_navigator and self.nav_out is not None and \
                    self.nav_out.state == NavState.COMPLETED:
                self._done_since = t if self._done_since is None else self._done_since
                if t - self._done_since >= 10.0:      # log 10 s of coasting after completion
                    break
            self.vessel.step(a.left, a.right, SIM_DT)
        return self

    def _log(self, t: float) -> None:
        st, e, L = self.vessel.s, self.est, self.log
        o, c, a = self.nav_out, self.ctrl_out, self.arb_out
        L["t"].append(t)
        L["x"].append(st.x); L["y"].append(st.y); L["psi"].append(st.psi)
        L["u"].append(st.u); L["v"].append(st.v); L["r"].append(st.r)
        L["est_x"].append(e.x if e else math.nan); L["est_y"].append(e.y if e else math.nan)
        L["est_psi"].append(e.yaw if e else math.nan)
        L["pos_std"].append(e.position_std if e else math.nan)
        L["hdg_std"].append(e.heading_std if e else math.nan)
        L["loc_state"].append(int(e.state) if e else 0)
        L["nav_state"].append(int(o.state) if o else -1)
        L["guid_mode"].append(int(o.mode) if o else -1)
        dh = (o.desired_heading if o and o.mode == GuidanceMode.HEADING else math.nan)
        if not self.sc.use_navigator and self.ctrl.cmd is not None and self.ctrl.cmd.mode == ControlMode.HEADING:
            dh = self.ctrl.cmd.heading
        L["des_heading"].append(dh)
        L["des_speed"].append(o.desired_speed if o else (self.ctrl.cmd.speed if self.ctrl.cmd else 0.0))
        L["ctrl_valid"].append(bool(c.valid) if c else False)
        L["req_left"].append(c.left if c else 0.0); L["req_right"].append(c.right if c else 0.0)
        L["out_left"].append(a.left if a else 0.0); L["out_right"].append(a.right if a else 0.0)
        L["source"].append(int(a.source) if a else 0)
        L["thrust_l"].append(st.thrust_l); L["thrust_r"].append(st.thrust_r)
        L["wp_index"].append(o.waypoint_index if o else 0)
        L["nearest_obstacle"].append(o.nearest_obstacle if o else math.inf)
        L["boundary_margin"].append(o.boundary_margin if o else math.nan)
        L["battery_wh"].append(self.battery_wh)
        L["heading_error"].append(angle_difference(dh, st.psi) if math.isfinite(dh) else math.nan)

    def arrays(self) -> dict[str, np.ndarray]:
        return {k: np.asarray(v, dtype=float) for k, v in self.log.items()}
