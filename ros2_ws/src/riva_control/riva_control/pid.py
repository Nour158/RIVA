"""PID controller with anti-windup, derivative on measurement and reset.

Design choices
  * Derivative on measurement (or on a supplied rate signal such as the
    gyro) avoids the "derivative kick" when the setpoint jumps.
  * Anti-windup by conditional integration (clamping): the integrator only
    accumulates when the output is not saturated, or when the error would
    drive the output back out of saturation. An absolute integrator limit
    is applied as a second guard.
  * Integral zone: the integrator only runs when |error| is below
    ``integral_zone`` so it corrects small steady offsets (current, a
    blocked wing, thruster mismatch) without winding up during large turns.
  * ``reset()`` clears the integrator and derivative memory; the caller
    resets on mode changes and large setpoint steps.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class PidGains:
    kp: float
    ki: float = 0.0
    kd: float = 0.0
    output_min: float = -1.0
    output_max: float = 1.0
    integrator_limit: float = 0.5        # max |ki * integral| contribution
    derivative_filter_tau_s: float = 0.1  # first-order low-pass on the derivative
    integral_zone: float = float("inf")   # integrate only while |error| < this

    def __post_init__(self) -> None:
        if self.output_min >= self.output_max:
            raise ValueError("output_min must be below output_max")
        if min(self.kp, self.ki, self.kd) < 0.0:
            raise ValueError("PID gains must be non-negative")


@dataclass
class PidTerms:
    p: float
    i: float
    d: float
    output: float
    saturated: bool


class Pid:
    def __init__(self, gains: PidGains) -> None:
        self.g = gains
        self.integral = 0.0
        self.prev_measurement: float | None = None
        self.d_filtered = 0.0
        self.last: PidTerms = PidTerms(0.0, 0.0, 0.0, 0.0, False)

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_measurement = None
        self.d_filtered = 0.0

    def update(self, error: float, dt: float, measurement: float | None = None,
               measurement_rate: float | None = None) -> float:
        """Advance one step.

        ``error``            setpoint - measurement (already wrapped for angles)
        ``measurement``      used for derivative-on-measurement if no rate is given
        ``measurement_rate`` d(measurement)/dt from a sensor (preferred)
        """
        if not math.isfinite(error):
            raise ValueError("PID error must be finite")
        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError("PID dt must be positive")
        g = self.g
        p = g.kp * error

        # derivative of the measurement (negative sign: d(error)/dt = -d(meas)/dt for a fixed setpoint)
        if measurement_rate is not None and math.isfinite(measurement_rate):
            d_raw = -measurement_rate
        elif measurement is not None and self.prev_measurement is not None:
            d_raw = -(measurement - self.prev_measurement) / dt
        else:
            d_raw = 0.0
        if measurement is not None:
            self.prev_measurement = measurement
        alpha = dt / (g.derivative_filter_tau_s + dt) if g.derivative_filter_tau_s > 0 else 1.0
        self.d_filtered += alpha * (d_raw - self.d_filtered)
        d = g.kd * self.d_filtered

        i_contrib = g.ki * self.integral
        unsat = p + i_contrib + d
        sat_hi, sat_lo = unsat >= g.output_max, unsat <= g.output_min
        # conditional integration: integrate unless it pushes further into saturation
        if g.ki > 0.0 and abs(error) < g.integral_zone and not ((sat_hi and error > 0) or (sat_lo and error < 0)):
            self.integral += error * dt
            lim = g.integrator_limit / g.ki
            self.integral = max(-lim, min(lim, self.integral))
        i_contrib = g.ki * self.integral
        out = p + i_contrib + d
        clipped = max(g.output_min, min(g.output_max, out))
        self.last = PidTerms(p, i_contrib, d, clipped, clipped != out)
        return clipped
