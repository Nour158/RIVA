"""Mock GNSS and IMU (owner: P1). Deterministic for a given seed.

The mocks produce what the real drivers would publish, NOT ground truth:
  GNSS (NEO-M8N class): position noise with a slowly wandering bias
    (multipath/atmosphere), optional velocity, dropouts, outliers and jumps.
    The default horizontal noise follows the receiver's 2.5 m CEP50 claim:
    sigma per axis = CEP50 / 1.1774 = 2.1 m (SELLER CLAIM; acceptance V13).
  IMU (BNO085 class): absolute yaw with noise and a slowly drifting
    magnetometer heading error, gyro with noise and bias, and failure modes.

Ground truth is passed in only to generate measurements; the localizer
never sees it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from riva_common.angles import wrap_angle


@dataclass
class GnssMockParams:
    rate_hz: float = 5.0
    sigma_m: float = 2.12                  # per axis (CEP50 2.5 m)
    bias_sigma_m: float = 0.8              # Gauss-Markov wander amplitude
    bias_tau_s: float = 60.0
    velocity_sigma_m_s: float = 0.05
    provide_velocity: bool = True
    report_covariance: bool = True
    latency_s: float = 0.0
    dropouts: list[tuple[float, float]] = field(default_factory=list)   # (start, end) s
    outliers: list[tuple[float, float, float]] = field(default_factory=list)  # (t, dx, dy) single fixes
    jump_at_s: float | None = None         # permanent offset from this time (e.g. bad datum)
    jump_m: tuple[float, float] = (0.0, 0.0)


@dataclass
class ImuMockParams:
    rate_hz: float = 50.0                  # 100 Hz on the robot; 50 Hz keeps the sims fast
    yaw_sigma_rad: float = 0.02
    yaw_bias_sigma_rad: float = 0.03       # magnetometer heading error wander (~1.7 deg)
    yaw_bias_tau_s: float = 120.0
    gyro_sigma_rad_s: float = 0.01
    gyro_bias_rad_s: float = 0.005
    report_yaw_variance: float = 0.06 ** 2
    failure_at_s: float | None = None      # IMU goes silent
    orientation_lost: list[tuple[float, float]] = field(default_factory=list)  # yaw NaN windows


@dataclass
class GnssReading:
    stamp: float
    east: float
    north: float
    var: float
    vel_east: float
    vel_north: float
    vel_var: float
    status: int = 0


@dataclass
class ImuReading:
    stamp: float
    yaw: float
    yaw_var: float
    gyro_z: float


class MockGnss:
    def __init__(self, params: GnssMockParams, seed: int) -> None:
        self.p = params
        self.rng = np.random.default_rng(seed)
        self.bias = np.zeros(2)
        self.next_t = 0.0

    def sample(self, t: float, x: float, y: float, vx: float, vy: float) -> GnssReading | None:
        if t + 1e-9 < self.next_t:
            return None
        dt = 1.0 / self.p.rate_hz
        self.next_t += dt
        a = math.exp(-dt / self.p.bias_tau_s)
        self.bias = a * self.bias + math.sqrt(1 - a * a) * self.p.bias_sigma_m * self.rng.standard_normal(2)
        n = self.p.sigma_m * self.rng.standard_normal(2)
        if any(s <= t < e for s, e in self.p.dropouts):
            return None
        ex, ny = x + self.bias[0] + n[0], y + self.bias[1] + n[1]
        for ot, dx, dy in self.p.outliers:
            if abs(t - ot) < dt / 2:
                ex, ny = ex + dx, ny + dy
        if self.p.jump_at_s is not None and t >= self.p.jump_at_s:
            ex, ny = ex + self.p.jump_m[0], ny + self.p.jump_m[1]
        var = (self.p.sigma_m ** 2 + self.p.bias_sigma_m ** 2) if self.p.report_covariance else math.nan
        if self.p.provide_velocity:
            vn = self.p.velocity_sigma_m_s * self.rng.standard_normal(2)
            ve, vnn, vv = vx + vn[0], vy + vn[1], self.p.velocity_sigma_m_s ** 2
        else:
            ve = vnn = vv = math.nan
        return GnssReading(t - self.p.latency_s, ex, ny, var, ve, vnn, vv)


class MockImu:
    def __init__(self, params: ImuMockParams, seed: int) -> None:
        self.p = params
        self.rng = np.random.default_rng(seed + 1000)
        self.yaw_bias = 0.0
        self.next_t = 0.0

    def sample(self, t: float, psi: float, r: float) -> ImuReading | None:
        if t + 1e-9 < self.next_t:
            return None
        dt = 1.0 / self.p.rate_hz
        self.next_t += dt
        if self.p.failure_at_s is not None and t >= self.p.failure_at_s:
            return None
        a = math.exp(-dt / self.p.yaw_bias_tau_s)
        self.yaw_bias = a * self.yaw_bias + math.sqrt(1 - a * a) * self.p.yaw_bias_sigma_rad * self.rng.standard_normal()
        yaw = wrap_angle(psi + self.yaw_bias + self.p.yaw_sigma_rad * self.rng.standard_normal())
        if any(s <= t < e for s, e in self.p.orientation_lost):
            yaw = math.nan
        gyro = r + self.p.gyro_bias_rad_s + self.p.gyro_sigma_rad_s * self.rng.standard_normal()
        return ImuReading(t, yaw, self.p.report_yaw_variance, gyro)
