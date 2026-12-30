"""ROS-independent motion controller (P3).

Inputs (each time-stamped):
  * guidance: HEADING mode (desired heading + speed), HOLD or IDLE  (from riva_navigation)
  * velocity request: surge speed + yaw rate                       (from /riva/cmd_vel)
  * state: yaw from localization, yaw rate from the gyro
Output: a normalised MotorRequest for the safety arbiter.

The controller never publishes to the actuators. The safety arbiter does.

Gains in the default configuration are SIMULATION gains tuned on the lite
simulator with ESTIMATED hydrodynamics; they must be re-tuned on the water.
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field

from riva_common.angles import angle_difference
from riva_control.actuation import MixerParams, SpeedFeedforward, ThrustMap, mix
from riva_control.pid import Pid, PidGains


class ControlMode(enum.IntEnum):
    NEUTRAL = 0
    HEADING = 1
    RATE = 2
    HOLD = 3


@dataclass
class ControllerParams:
    # SIMULATION gains (lite simulator, estimated hydrodynamics): see results/lite_sim/heading_gain_search.json
    heading_gains: PidGains = field(default_factory=lambda: PidGains(
        kp=1.2, ki=0.2, kd=2.0, output_min=-0.6, output_max=0.6, integrator_limit=0.3,
        integral_zone=math.radians(15.0)))
    rate_gains: PidGains = field(default_factory=lambda: PidGains(
        kp=1.2, ki=0.3, kd=0.0, output_min=-0.6, output_max=0.6, integrator_limit=0.2))
    rate_feedforward_per_rad_s: float = 1.0   # yaw command per rad/s requested (ESTIMATE)
    max_yaw_rate_rad_s: float = 0.5
    max_speed_m_s: float = 0.5
    command_timeout_s: float = 0.5            # stale guidance/cmd_vel -> neutral (matches hardware yaml)
    state_timeout_s: float = 0.3              # stale yaw/gyro -> neutral
    reset_on_heading_step_rad: float = math.radians(60.0)
    mixer: MixerParams = field(default_factory=MixerParams)
    thrust_map: ThrustMap = field(default_factory=ThrustMap)
    feedforward: SpeedFeedforward = field(default_factory=SpeedFeedforward)


@dataclass
class ControlInput:
    stamp: float
    mode: ControlMode
    heading: float = math.nan     # HEADING mode
    speed: float = 0.0            # HEADING and RATE modes, m/s
    yaw_rate: float = 0.0         # RATE mode, rad/s


@dataclass
class ControlOutput:
    valid: bool
    left: float
    right: float
    left_thrust_n_est: float
    right_thrust_n_est: float
    mode: ControlMode
    heading_error: float
    surge_cmd: float
    yaw_cmd: float
    diagnostics: dict


class MotionController:
    def __init__(self, params: ControllerParams | None = None) -> None:
        self.p = params or ControllerParams()
        self.heading_pid = Pid(self.p.heading_gains)
        self.rate_pid = Pid(self.p.rate_gains)
        self.cmd: ControlInput | None = None
        self.yaw: float | None = None
        self.yaw_stamp = -math.inf
        self.gyro: float | None = None
        self.gyro_stamp = -math.inf
        self.last_mode = ControlMode.NEUTRAL
        self.last_heading_sp: float | None = None
        self.last_t: float | None = None

    # ---------------------------------------------------------------- inputs
    def set_command(self, cmd: ControlInput) -> None:
        if cmd.mode == ControlMode.HEADING and not math.isfinite(cmd.heading):
            raise ValueError("HEADING command needs a finite heading")
        if not math.isfinite(cmd.speed) or cmd.speed < 0.0:
            raise ValueError("speed must be finite and non-negative (no reverse transit)")
        self.cmd = cmd

    def set_yaw(self, yaw: float, stamp: float) -> None:
        if math.isfinite(yaw):
            self.yaw, self.yaw_stamp = yaw, stamp

    def set_gyro(self, rate: float, stamp: float) -> None:
        if math.isfinite(rate):
            self.gyro, self.gyro_stamp = rate, stamp

    # ------------------------------------------------------------------ step
    def _neutral(self, reason: str, mode: ControlMode = ControlMode.NEUTRAL) -> ControlOutput:
        self.heading_pid.reset()
        self.rate_pid.reset()
        self.last_mode = mode
        return ControlOutput(False, 0.0, 0.0, 0.0, 0.0, mode, math.nan, 0.0, 0.0, {"reason": reason})

    def step(self, now: float) -> ControlOutput:
        dt = 0.05 if self.last_t is None else max(1e-3, min(now - self.last_t, 0.5))
        self.last_t = now
        c, p = self.cmd, self.p
        if c is None:
            return self._neutral("no command received")
        if now - c.stamp > p.command_timeout_s:
            return self._neutral(f"command stale ({now - c.stamp:.2f} s)")
        if c.mode in (ControlMode.NEUTRAL, ControlMode.HOLD):
            return self._neutral("hold requested" if c.mode == ControlMode.HOLD else "idle", c.mode)
        gyro_ok = self.gyro is not None and now - self.gyro_stamp <= p.state_timeout_s
        yaw_ok = self.yaw is not None and now - self.yaw_stamp <= p.state_timeout_s

        speed = min(c.speed, p.max_speed_m_s)
        surge = p.feedforward.surge_command(speed, p.thrust_map)
        if c.mode != self.last_mode:
            self.heading_pid.reset()
            self.rate_pid.reset()
        self.last_mode = c.mode

        heading_error = math.nan
        if c.mode == ControlMode.HEADING:
            if not yaw_ok:
                return self._neutral("heading unavailable or stale")
            if self.last_heading_sp is not None and \
                    abs(angle_difference(c.heading, self.last_heading_sp)) > p.reset_on_heading_step_rad:
                self.heading_pid.reset()
            self.last_heading_sp = c.heading
            heading_error = angle_difference(c.heading, self.yaw)  # wrapped: never turns the long way
            yaw_cmd = self.heading_pid.update(heading_error, dt, measurement=self.yaw,
                                              measurement_rate=self.gyro if gyro_ok else None)
            terms = self.heading_pid.last
        else:  # RATE
            r_des = max(-p.max_yaw_rate_rad_s, min(p.max_yaw_rate_rad_s, c.yaw_rate))
            ff = p.rate_feedforward_per_rad_s * r_des
            if gyro_ok:
                fb = self.rate_pid.update(r_des - self.gyro, dt)
                terms = self.rate_pid.last
            else:
                fb, terms = 0.0, None   # open loop when the gyro is stale
            lim = p.rate_gains.output_max
            yaw_cmd = max(-lim, min(lim, ff + fb))
        left, right = mix(surge, yaw_cmd, p.mixer)
        tm = p.thrust_map
        diag = {"dt": dt, "gyro_ok": gyro_ok, "yaw_ok": yaw_ok, "speed_request": speed}
        if terms is not None:
            diag.update(p=terms.p, i=terms.i, d=terms.d, pid_saturated=terms.saturated)
        diag["mixer_saturated"] = (abs(left - (surge - yaw_cmd)) > 1e-9) or (abs(right - (surge + yaw_cmd)) > 1e-9)
        return ControlOutput(True, left, right, tm.thrust(left), tm.thrust(right), c.mode,
                             heading_error, surge, yaw_cmd, diag)
