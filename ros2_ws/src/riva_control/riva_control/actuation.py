"""From a desired motion to actuator signals, keeping each layer separate.

  1. desired vessel velocity        m/s            (navigation / teleop)
  2. desired heading or yaw rate    rad, rad/s     (navigation / teleop)
  3. normalised motor command       [-1, 1]        (mixer output)          <- this module
  4. physical thrust                N              (ThrustMap: ESTIMATE until bollard test V01)
  5. ESC command                    microseconds   (EscMap: from the ESC/thruster datasheet)

A normalised command is NOT assumed proportional to thrust. ThrustMap is a
piecewise-linear table that the team replaces with measured bollard data;
the default table is labelled as a seller-claim-based placeholder.
"""
from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, field


@dataclass
class MixerParams:
    reversible: bool = True          # U2 + bidirectional ESC; set False for forward-only (e.g. bilge pump)
    yaw_priority: bool = True        # keep the turning difference when saturated (reduce surge first)
    max_command: float = 1.0         # global cap on |normalised command|


def mix(surge: float, yaw: float, p: MixerParams) -> tuple[float, float]:
    """Differential mixing. Positive yaw turns left (CCW), so the starboard (right) side pushes more.

    left = surge - yaw, right = surge + yaw, then saturation handling.
    """
    if not (math.isfinite(surge) and math.isfinite(yaw)):
        raise ValueError("mixer inputs must be finite")
    lo = -p.max_command if p.reversible else 0.0
    hi = p.max_command
    left, right = surge - yaw, surge + yaw
    if p.yaw_priority:
        # shift both sides by the same amount so the difference (turning moment) is preserved
        over = max(left, right) - hi
        if over > 0:
            left -= over
            right -= over
        under = lo - min(left, right)
        if under > 0:
            left += under
            right += under
    return max(lo, min(hi, left)), max(lo, min(hi, right))


@dataclass
class ThrustMap:
    """Normalised command -> thrust (N) for ONE thruster, piecewise linear and monotonic.

    Default points: 1.6 kgf (15.7 N) forward at full command is the APISQUEEN
    U2 seller claim at 12 V; reverse 70 % and the 5 % deadband are ASSUMED.
    Replace with the measured curve from test V01 before trusting thrust values.
    """
    commands: list[float] = field(default_factory=lambda: [-1.0, -0.05, 0.05, 1.0])
    thrust_n: list[float] = field(default_factory=lambda: [-11.0, 0.0, 0.0, 15.7])
    calibrated: bool = False

    def __post_init__(self) -> None:
        if len(self.commands) != len(self.thrust_n) or len(self.commands) < 2:
            raise ValueError("thrust map needs matching command/thrust lists")
        if any(b <= a for a, b in zip(self.commands, self.commands[1:])):
            raise ValueError("thrust map commands must increase")
        if any(b < a for a, b in zip(self.thrust_n, self.thrust_n[1:])):
            raise ValueError("thrust map must be monotonic")

    def thrust(self, cmd: float) -> float:
        c = max(self.commands[0], min(self.commands[-1], cmd))
        i = max(1, min(len(self.commands) - 1, bisect.bisect_left(self.commands, c)))
        c0, c1 = self.commands[i - 1], self.commands[i]
        t0, t1 = self.thrust_n[i - 1], self.thrust_n[i]
        return t0 + (t1 - t0) * (c - c0) / (c1 - c0)

    def command_for(self, thrust_n: float) -> float:
        """Inverse map (smallest-magnitude command giving that thrust); clipped to the table."""
        t = max(self.thrust_n[0], min(self.thrust_n[-1], thrust_n))
        if t == 0.0:
            return 0.0
        pts = list(zip(self.thrust_n, self.commands))
        for (t0, c0), (t1, c1) in zip(pts, pts[1:]):
            if t1 > t0 and t0 <= t <= t1:
                return c0 + (c1 - c0) * (t - t0) / (t1 - t0)
        return self.commands[-1] if t > 0 else self.commands[0]


@dataclass
class EscMap:
    """Normalised command -> ESC pulse width (us).

    Defaults follow the U2 manual (1.0-1.5 ms reverse, 1.5 ms neutral,
    1.5-2.0 ms forward). For a forward-only ESC set reversible=False and
    neutral_us to the ESC's zero-throttle pulse.
    """
    neutral_us: int = 1500
    min_us: int = 1100
    max_us: int = 1900
    deadband: float = 0.02
    reversible: bool = True

    def pulse(self, cmd: float) -> int:
        if not math.isfinite(cmd) or abs(cmd) < self.deadband:
            return self.neutral_us
        if cmd > 0:
            return int(round(self.neutral_us + min(cmd, 1.0) * (self.max_us - self.neutral_us)))
        if not self.reversible:
            return self.neutral_us
        return int(round(self.neutral_us + max(cmd, -1.0) * (self.neutral_us - self.min_us)))


@dataclass
class SpeedFeedforward:
    """Open-loop speed -> surge command from the ESTIMATED resistance curve.

    R(u) = xu*u + xuu*u|u| with Rev G estimates (13.37 N at 0.40 m/s with
    wings at 30 deg). There is no closed-loop speed control: GNSS speed is not
    yet a credible surge-speed measurement at 0.4 m/s with 2.5 m CEP.
    """
    xu: float = 2.0
    xuu: float = 83.6
    thrusters: int = 2

    def surge_command(self, speed_m_s: float, tmap: ThrustMap) -> float:
        if speed_m_s <= 0.0:
            return 0.0
        drag = self.xu * speed_m_s + self.xuu * speed_m_s * speed_m_s
        return tmap.command_for(drag / self.thrusters)


@dataclass
class RampLimiter:
    """Limits how fast a normalised command may change (per second)."""
    rise_per_s: float = 0.8              # 0 -> full in 1.25 s
    fall_per_s: float = 1.5              # back to neutral faster than spinning up
    value: float = 0.0

    def step(self, target: float, dt: float) -> float:
        if dt <= 0:
            return self.value
        if abs(target) > abs(self.value) and (target * self.value >= 0):
            rate = self.rise_per_s            # magnitude increasing in the same direction
        else:
            rate = self.fall_per_s            # decreasing or reversing (passes through zero)
        delta = max(-rate * dt, min(rate * dt, target - self.value))
        self.value += delta
        return self.value

    def reset(self, value: float = 0.0) -> None:
        self.value = value
