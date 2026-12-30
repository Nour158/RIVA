"""Localization pipeline: validation -> EKF -> quality assessment.

This module contains no ROS code. The ROS node (``localization_node.py``)
converts messages into :class:`GnssSample` / :class:`ImuSample`, calls
:class:`Localizer`, and publishes the :class:`Estimate`.

States reported (riva_interfaces/LocalizationStatus):
  INITIALIZING  no accepted GNSS fix and IMU heading yet
  OK            GNSS fresh and accepted, IMU healthy, uncertainty within limits
  DEGRADED      dead reckoning (GNSS stale or rejected) or heading uncertainty high
  LOST          uncertainty beyond limits or IMU silent: navigation must stop
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field

import numpy as np

from riva_common.angles import wrap_angle
from riva_localization.ekf import EkfNoise, IDX_BG, IDX_PSI, PlanarEkf
from riva_localization.sensor_checks import (GnssSample, ImuHealth, ImuSample, RateMonitor,
                                             TimestampValidator)


class LocState(enum.IntEnum):
    INITIALIZING = 0
    OK = 1
    DEGRADED = 2
    LOST = 3


@dataclass
class LocalizerParams:
    """Tuning and limits. Defaults target the NEO-M8N + BNO085 candidates (ESTIMATES)."""

    gnss_timeout_s: float = 1.0           # 5 Hz receiver: 5 missed fixes -> stale
    imu_timeout_s: float = 0.2            # 100 Hz IMU
    gnss_default_std_m: float = 2.5       # used when the fix carries no covariance
    gnss_min_std_m: float = 0.05          # floor on the reported accuracy
    gnss_velocity_default_std_m_s: float = 0.1
    use_gnss_velocity: bool = True
    yaw_default_std_rad: float = 0.06     # ~3.4 deg: magnetometer heading, ESTIMATE
    yaw_gate: bool = True
    degraded_heading_std_rad: float = 0.15
    lost_position_std_m: float = 8.0
    lost_heading_std_rad: float = 0.5
    velocity_valid_after_s: float = 2.0   # GNSS healthy this long before velocity is trusted
    jump_confirm_count: int = 5           # consecutive rejected fixes that agree -> real jump
    jump_consistency_m: float = 3.0
    max_out_of_order_s: float = 0.1
    max_sample_age_s: float = 0.5
    accel_std_m_s2: float = 0.15
    gyro_noise_std_rad_s: float = 0.01
    gyro_bias_walk_std: float = 1e-4


@dataclass
class Estimate:
    """Snapshot of the filter for publication."""

    stamp: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float
    covariance: np.ndarray
    state: LocState
    position_std: float
    heading_std: float
    gnss_ok: bool
    imu_ok: bool
    velocity_valid: bool
    gnss_age: float
    imu_age: float
    gnss_rejected_total: int
    recoveries_total: int
    reasons: list[str] = field(default_factory=list)

    @property
    def valid(self) -> bool:
        """True when navigation may use the pose (OK or DEGRADED)."""
        return self.state in (LocState.OK, LocState.DEGRADED)


class Localizer:
    """GNSS + IMU localization with validation, gating, dropout and jump handling."""

    def __init__(self, params: LocalizerParams | None = None) -> None:
        self.p = params or LocalizerParams()
        self.ekf = PlanarEkf(EkfNoise(self.p.accel_std_m_s2, self.p.gyro_noise_std_rad_s,
                                      self.p.gyro_bias_walk_std))
        self.t_filter: float | None = None
        self.gnss_ts = TimestampValidator(max_age_s=self.p.max_sample_age_s)
        self.imu_ts = TimestampValidator(max_age_s=self.p.max_sample_age_s)
        self.gnss_rate = RateMonitor(self.p.gnss_timeout_s)
        self.imu_rate = RateMonitor(self.p.imu_timeout_s)
        self.imu_health = ImuHealth()
        self.last_gyro: float | None = None
        self.gnss_rejected_total = 0
        self.recoveries_total = 0
        self.gnss_ok_since: float | None = None
        self._pending_jump: list[tuple[float, float]] = []
        self._events: list[str] = []
        self.last_imu_fault = ""

    # ---------------------------------------------------------------- time
    def _advance(self, stamp: float) -> float:
        """Predict the filter to ``stamp``; returns the time the update applies at."""
        if self.t_filter is None:
            self.t_filter = stamp
            return stamp
        if stamp < self.t_filter:
            # slightly out of order across sensors: apply at filter time
            return self.t_filter
        dt = stamp - self.t_filter
        gyro = self.last_gyro if self.imu_rate.alive(stamp) else None
        while dt > 1e-9:
            step = min(dt, 0.1)
            self.ekf.predict(step, gyro)
            dt -= step
        self.t_filter = stamp
        return stamp

    # ----------------------------------------------------------------- IMU
    def process_imu(self, s: ImuSample, now: float) -> bool:
        """Validate and apply one IMU sample. Returns True if it was used."""
        ok, why = self.imu_ts.check(s.stamp, now)
        if ok:
            ok, why = self.imu_health.check(s)
        if not ok:
            self.last_imu_fault = why
            return False
        if self.t_filter is not None and self.t_filter - s.stamp > self.p.max_out_of_order_s:
            return False
        self._advance(s.stamp)
        if not math.isnan(s.gyro_z):
            self.last_gyro = s.gyro_z
        self.imu_rate.mark(s.stamp)
        if not math.isnan(s.yaw):
            var = s.yaw_var_rad2 if math.isfinite(s.yaw_var_rad2) and s.yaw_var_rad2 > 0 else \
                self.p.yaw_default_std_rad ** 2
            if not self.ekf.heading_initialized:
                self.ekf.initialize_heading(s.yaw, var)
            else:
                self.ekf.update_yaw(wrap_angle(s.yaw), var, gate=self.p.yaw_gate)
        return True

    # ---------------------------------------------------------------- GNSS
    def process_gnss(self, s: GnssSample, now: float) -> bool:
        """Validate and apply one GNSS fix. Returns True if it was accepted."""
        ok, _ = self.gnss_ts.check(s.stamp, now)
        if not ok or s.status < 0 or not (math.isfinite(s.east) and math.isfinite(s.north)):
            return False
        if self.t_filter is not None and self.t_filter - s.stamp > self.p.max_out_of_order_s:
            return False
        std = math.sqrt(s.horizontal_var_m2) if math.isfinite(s.horizontal_var_m2) and \
            s.horizontal_var_m2 > 0 else self.p.gnss_default_std_m
        var = max(std, self.p.gnss_min_std_m) ** 2
        self._advance(s.stamp)
        if not self.ekf.position_initialized:
            self.ekf.initialize_position(s.east, s.north, var)
            self._accept_gnss(s)
            return True
        res = self.ekf.update_position(s.east, s.north, np.diag([var, var]))
        if res.accepted:
            self._pending_jump.clear()
            self._accept_gnss(s)
            if self.p.use_gnss_velocity and math.isfinite(s.vel_east) and math.isfinite(s.vel_north):
                vstd = math.sqrt(s.vel_var_m2_s2) if math.isfinite(s.vel_var_m2_s2) else \
                    self.p.gnss_velocity_default_std_m_s
                self.ekf.update_velocity(s.vel_east, s.vel_north, np.diag([vstd ** 2] * 2))
            return True
        # rejected by the innovation gate: outlier or a genuine jump?
        self.gnss_rejected_total += 1
        self._pending_jump.append((s.east, s.north))
        if self._is_confirmed_jump():
            self.ekf.initialize_position(s.east, s.north, max(var, 4.0))
            self.recoveries_total += 1
            self._events.append(f"position re-initialised after {len(self._pending_jump)} consistent rejected fixes")
            self._pending_jump.clear()
            self._accept_gnss(s)
            return True
        return False

    def _accept_gnss(self, s: GnssSample) -> None:
        if not self.gnss_rate.alive(s.stamp):
            self.gnss_ok_since = s.stamp
        elif self.gnss_ok_since is None:
            self.gnss_ok_since = s.stamp
        self.gnss_rate.mark(s.stamp)

    def _is_confirmed_jump(self) -> bool:
        pts = self._pending_jump
        if len(pts) < self.p.jump_confirm_count:
            return False
        recent = pts[-self.p.jump_confirm_count:]
        cx = sum(p[0] for p in recent) / len(recent)
        cy = sum(p[1] for p in recent) / len(recent)
        return all(math.hypot(p[0] - cx, p[1] - cy) <= self.p.jump_consistency_m for p in recent)

    # ------------------------------------------------------------ estimate
    def estimate(self, now: float) -> Estimate:
        """Predict to ``now`` (without consuming data) and assess quality."""
        if self.t_filter is not None and now > self.t_filter:
            self._advance(now)
        e = self.ekf
        gnss_ok = self.gnss_rate.alive(now)
        imu_ok = self.imu_rate.alive(now)
        if not gnss_ok:
            self.gnss_ok_since = None
        pos_std = e.position_std()
        hdg_std = e.heading_std()
        reasons: list[str] = list(self._events)
        self._events.clear()
        if not (e.position_initialized and e.heading_initialized):
            state = LocState.INITIALIZING
            reasons.append("waiting for first GNSS fix" if not e.position_initialized
                           else "waiting for IMU heading")
        else:
            state = LocState.OK
            if not gnss_ok:
                state = LocState.DEGRADED
                reasons.append(f"GNSS stale for {self.gnss_rate.age(now):.1f} s: dead reckoning")
            if hdg_std > self.p.degraded_heading_std_rad:
                state = LocState.DEGRADED
                reasons.append(f"heading std {math.degrees(hdg_std):.1f} deg")
            if not imu_ok:
                state = LocState.LOST
                reasons.append(f"IMU silent for {self.imu_rate.age(now):.2f} s"
                               + (f" ({self.last_imu_fault})" if self.last_imu_fault else ""))
            if pos_std > self.p.lost_position_std_m:
                state = LocState.LOST
                reasons.append(f"position std {pos_std:.1f} m above limit")
            if hdg_std > self.p.lost_heading_std_rad:
                state = LocState.LOST
                reasons.append(f"heading std {math.degrees(hdg_std):.0f} deg above limit")
        velocity_valid = (gnss_ok and self.gnss_ok_since is not None
                          and now - self.gnss_ok_since >= self.p.velocity_valid_after_s)
        yaw_rate = (self.last_gyro - e.x[IDX_BG]) if (self.last_gyro is not None and imu_ok) else 0.0
        return Estimate(
            stamp=now, x=float(e.x[0]), y=float(e.x[1]), yaw=float(e.x[IDX_PSI]),
            vx=float(e.x[2]), vy=float(e.x[3]), yaw_rate=float(yaw_rate), covariance=e.P.copy(),
            state=state, position_std=pos_std, heading_std=hdg_std, gnss_ok=gnss_ok, imu_ok=imu_ok,
            velocity_valid=velocity_valid, gnss_age=self.gnss_rate.age(now), imu_age=self.imu_rate.age(now),
            gnss_rejected_total=self.gnss_rejected_total, recoveries_total=self.recoveries_total,
            reasons=reasons)
