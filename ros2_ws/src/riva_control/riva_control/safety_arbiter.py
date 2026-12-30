"""Safety arbiter: the ONLY component that produces the final actuator command.

Priority (highest first):
  1. ESTOP     software E-stop (latched) or hardware E-stop reported by the MCU
  2. MANUAL    a fresh, valid manual request (RC / teleop) always beats autonomy
  3. AUTO      a fresh controller request, only if the supervisor heartbeat is alive
  4. NEUTRAL   anything else (no source, stale source, lost heartbeat)

All non-E-stop outputs go through ramp limits. E-stop and stale inputs drop to
neutral immediately (no ramp: neutral is the safe state for a boat without
brakes). The E-stop latch is cleared only by an explicit reset while every
input is neutral or stale.

This is a software layer. It does not replace the hardware E-stop chain
(K1/K2 relays and the MCU watchdog), which must work with the Pi switched off.
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field

from riva_control.actuation import EscMap, RampLimiter, ThrustMap


class Source(enum.IntEnum):
    """Matches riva_interfaces/ActuatorCommand SOURCE_* constants."""
    NEUTRAL = 0
    AUTO = 1
    MANUAL = 2
    ESTOP = 3


@dataclass
class MotorRequestIn:
    stamp: float
    valid: bool
    left: float
    right: float


@dataclass
class ArbiterParams:
    auto_timeout_s: float = 0.5
    manual_timeout_s: float = 0.5
    heartbeat_timeout_s: float = 1.0
    require_heartbeat: bool = True
    rise_per_s: float = 0.8
    fall_per_s: float = 1.5
    esc: EscMap = field(default_factory=EscMap)
    thrust_map: ThrustMap = field(default_factory=ThrustMap)


@dataclass
class ArbiterOutput:
    source: Source
    left: float
    right: float
    left_us: int
    right_us: int
    left_thrust_n_est: float
    right_thrust_n_est: float
    estop_latched: bool
    manual_active: bool
    auto_stale: bool
    heartbeat_lost: bool
    faults: list[str]


class SafetyArbiter:
    def __init__(self, params: ArbiterParams | None = None) -> None:
        self.p = params or ArbiterParams()
        self.auto: MotorRequestIn | None = None
        self.manual: MotorRequestIn | None = None
        self.heartbeat_stamp = -math.inf
        self.estop_latched = False
        self.estop_reason = ""
        self.hw_estop = False
        self.ramp_l = RampLimiter(self.p.rise_per_s, self.p.fall_per_s)
        self.ramp_r = RampLimiter(self.p.rise_per_s, self.p.fall_per_s)
        self.last_t: float | None = None
        self.last_source = Source.NEUTRAL

    # ----------------------------------------------------------------- inputs
    @staticmethod
    def _sanitize(req: MotorRequestIn) -> MotorRequestIn:
        if not (math.isfinite(req.left) and math.isfinite(req.right)):
            return MotorRequestIn(req.stamp, False, 0.0, 0.0)
        return MotorRequestIn(req.stamp, req.valid, max(-1.0, min(1.0, req.left)),
                              max(-1.0, min(1.0, req.right)))

    def on_auto(self, req: MotorRequestIn) -> None:
        self.auto = self._sanitize(req)

    def on_manual(self, req: MotorRequestIn) -> None:
        self.manual = self._sanitize(req)

    def on_heartbeat(self, stamp: float) -> None:
        self.heartbeat_stamp = stamp

    def on_hardware_estop(self, active: bool) -> None:
        self.hw_estop = active

    def trigger_estop(self, reason: str = "software E-stop") -> None:
        self.estop_latched = True
        self.estop_reason = reason

    def reset_estop(self, now: float) -> tuple[bool, str]:
        """Clear the latch only when no source is asking for motion."""
        if self.hw_estop:
            return False, "hardware E-stop still active"
        for name, req, to in (("auto", self.auto, self.p.auto_timeout_s),
                              ("manual", self.manual, self.p.manual_timeout_s)):
            if req is not None and req.valid and now - req.stamp <= to and \
                    (abs(req.left) > 0.02 or abs(req.right) > 0.02):
                return False, f"{name} source is still commanding motion"
        self.estop_latched = False
        self.estop_reason = ""
        return True, "E-stop reset"

    # ------------------------------------------------------------------- step
    def _fresh(self, req: MotorRequestIn | None, timeout: float, now: float) -> bool:
        return req is not None and req.valid and 0.0 <= now - req.stamp <= timeout

    def step(self, now: float) -> ArbiterOutput:
        dt = 0.02 if self.last_t is None else max(0.0, min(now - self.last_t, 0.5))
        self.last_t = now
        p = self.p
        faults: list[str] = []
        manual_ok = self._fresh(self.manual, p.manual_timeout_s, now)
        auto_ok = self._fresh(self.auto, p.auto_timeout_s, now)
        hb_lost = p.require_heartbeat and now - self.heartbeat_stamp > p.heartbeat_timeout_s
        auto_stale = self.auto is not None and self.auto.valid and not auto_ok

        if self.estop_latched or self.hw_estop:
            source = Source.ESTOP
            faults.append(self.estop_reason or "hardware E-stop")
            target = (0.0, 0.0)
        elif manual_ok:
            source = Source.MANUAL
            target = (self.manual.left, self.manual.right)
        elif auto_ok and not hb_lost:
            source = Source.AUTO
            target = (self.auto.left, self.auto.right)
        else:
            source = Source.NEUTRAL
            target = (0.0, 0.0)
            if auto_stale:
                faults.append("auto command stale")
            if hb_lost and auto_ok:
                faults.append("supervisor heartbeat lost")

        if source in (Source.ESTOP, Source.NEUTRAL):
            # immediate neutral, no ramp
            self.ramp_l.reset(0.0)
            self.ramp_r.reset(0.0)
            left = right = 0.0
        else:
            # the ramp state is shared between AUTO and MANUAL, so a hand-over does not jump
            left = self.ramp_l.step(target[0], dt)
            right = self.ramp_r.step(target[1], dt)
        self.last_source = source
        tm = p.thrust_map
        return ArbiterOutput(source, left, right, p.esc.pulse(left), p.esc.pulse(right),
                             tm.thrust(left), tm.thrust(right), self.estop_latched or self.hw_estop,
                             manual_ok, auto_stale, hb_lost, faults)
