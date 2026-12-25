"""Input validation for GNSS and IMU samples.

Every sample is checked before it reaches the filter. A rejected sample is
counted and reported; it never silently changes the estimate.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class TimestampValidator:
    """Rejects samples that are non-finite, too old, from the future or out of order."""

    max_age_s: float = 0.5          # older than this on arrival -> reject
    max_future_s: float = 0.05      # clock skew tolerance
    last_stamp: float = -math.inf
    rejected: int = 0

    def check(self, stamp: float, now: float) -> tuple[bool, str]:
        reason = ""
        if not math.isfinite(stamp):
            reason = "non-finite timestamp"
        elif stamp > now + self.max_future_s:
            reason = f"timestamp {stamp - now:.3f} s in the future"
        elif now - stamp > self.max_age_s:
            reason = f"sample {now - stamp:.3f} s old"
        elif stamp <= self.last_stamp:
            reason = "timestamp not increasing"
        if reason:
            self.rejected += 1
            return False, reason
        self.last_stamp = stamp
        return True, ""


@dataclass
class RateMonitor:
    """Detects a dropout: no accepted sample within ``timeout_s``."""

    timeout_s: float
    last_ok: float = -math.inf

    def mark(self, stamp: float) -> None:
        self.last_ok = stamp

    def age(self, now: float) -> float:
        return now - self.last_ok

    def alive(self, now: float) -> bool:
        return self.age(now) <= self.timeout_s


@dataclass
class GnssSample:
    """A GNSS fix already converted to the map frame."""

    stamp: float
    east: float
    north: float
    status: int                     # sensor_msgs/NavSatStatus: -1 no fix, 0 fix, 1 SBAS, 2 GBAS
    horizontal_var_m2: float        # NaN if the receiver gave no covariance
    vel_east: float = math.nan      # m/s, NaN if not provided
    vel_north: float = math.nan
    vel_var_m2_s2: float = math.nan


@dataclass
class ImuSample:
    """IMU data relevant to planar localization."""

    stamp: float
    yaw: float                      # rad ENU, NaN if orientation unavailable
    yaw_var_rad2: float             # NaN if not provided by the driver
    gyro_z: float                   # rad/s, NaN if unavailable


@dataclass
class ImuHealth:
    """Flags an IMU that produced invalid, frozen or physically impossible data."""

    max_gyro_rad_s: float = 4.0     # far above anything a 35 kg catamaran can do
    stuck_samples: int = 200        # identical readings in a row -> frozen sensor
    _last: tuple[float, float] | None = None
    _same: int = 0
    faults: list[str] = field(default_factory=list)

    def check(self, s: ImuSample) -> tuple[bool, str]:
        if math.isnan(s.gyro_z) and math.isnan(s.yaw):
            return False, "IMU sample has neither orientation nor gyro"
        if not math.isnan(s.gyro_z) and abs(s.gyro_z) > self.max_gyro_rad_s:
            return False, f"gyro {s.gyro_z:.2f} rad/s beyond plausible limit"
        key = (s.yaw, s.gyro_z)
        if key == self._last:
            self._same += 1
        else:
            self._same = 0
        self._last = key
        if self._same >= self.stuck_samples:
            return False, "IMU output frozen"
        return True, ""
