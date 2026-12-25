"""Unit tests for P1 localization cores (run without ROS: python -m pytest)."""
import math

import numpy as np
import pytest

from riva_common.angles import (angle_difference, compass_to_enu_yaw, quaternion_from_yaw,
                                wrap_angle, yaw_from_quaternion)
from riva_localization.ekf import PlanarEkf
from riva_localization.geodesy import LocalTangentPlane, ecef_to_geodetic, geodetic_to_ecef
from riva_localization.localizer import Localizer, LocalizerParams, LocState
from riva_localization.sensor_checks import GnssSample, ImuSample, TimestampValidator

DATUM = (31.2001, 29.9187, 0.0)   # Alexandria (illustrative datum)


def test_wrap_angle_range_and_values():
    assert wrap_angle(math.pi) == pytest.approx(-math.pi)
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap_angle(-7.0) == pytest.approx(-7.0 + 2 * math.pi)
    for a in np.linspace(-20, 20, 101):
        w = wrap_angle(float(a))
        assert -math.pi <= w < math.pi
    with pytest.raises(ValueError):
        wrap_angle(float("nan"))


def test_angle_difference_crosses_180():
    # from +170 deg to -170 deg is a 20 deg left turn, not 340 deg right
    assert math.degrees(angle_difference(math.radians(-170), math.radians(170))) == pytest.approx(20.0)
    assert math.degrees(angle_difference(math.radians(170), math.radians(-170))) == pytest.approx(-20.0)


def test_quaternion_yaw_round_trip_and_bad_input():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.1):
        assert yaw_from_quaternion(*quaternion_from_yaw(yaw)) == pytest.approx(yaw, abs=1e-12)
    with pytest.raises(ValueError):
        yaw_from_quaternion(0, 0, 0, 0)


def test_compass_conversion():
    assert compass_to_enu_yaw(0.0) == pytest.approx(math.pi / 2)        # north
    assert compass_to_enu_yaw(math.pi / 2) == pytest.approx(0.0)        # east


def test_ecef_round_trip():
    lat, lon, alt = 31.2, 29.9, 12.0
    back = ecef_to_geodetic(*geodetic_to_ecef(lat, lon, alt))
    assert back[0] == pytest.approx(lat, abs=1e-9)
    assert back[1] == pytest.approx(lon, abs=1e-9)
    assert back[2] == pytest.approx(alt, abs=1e-4)


def test_enu_known_offsets():
    ltp = LocalTangentPlane(*DATUM)
    e, n, u = ltp.to_enu(DATUM[0] + 0.001, DATUM[1], 0.0)
    assert e == pytest.approx(0.0, abs=1e-3)
    assert n == pytest.approx(110.9, abs=0.3)        # 0.001 deg latitude ~ 110.9 m at 31 deg N
    e, n, u = ltp.to_enu(DATUM[0], DATUM[1] + 0.001, 0.0)
    assert e == pytest.approx(95.3, abs=0.3)         # 0.001 deg longitude ~ 95.3 m at 31 deg N
    lat, lon, _ = ltp.to_geodetic(25.0, -40.0, 0.0)
    e2, n2, _ = ltp.to_enu(lat, lon, 0.0)
    assert (e2, n2) == pytest.approx((25.0, -40.0), abs=1e-6)


def test_geodetic_rejects_invalid():
    with pytest.raises(ValueError):
        LocalTangentPlane(95.0, 0.0)
    with pytest.raises(ValueError):
        geodetic_to_ecef(float("nan"), 0.0, 0.0)


def test_timestamp_validator():
    v = TimestampValidator(max_age_s=0.5, max_future_s=0.05)
    assert v.check(10.0, 10.1)[0]
    assert not v.check(10.0, 10.2)[0]            # repeated stamp
    assert not v.check(9.0, 10.2)[0]             # too old
    assert not v.check(11.0, 10.2)[0]            # future
    assert not v.check(float("nan"), 10.2)[0]
    assert v.rejected == 4


def test_ekf_converges_on_static_position():
    ekf = PlanarEkf()
    ekf.initialize_position(5.0, -3.0, 4.0)
    ekf.initialize_heading(0.2, 0.01)
    rng = np.random.default_rng(1)
    for _ in range(200):
        ekf.predict(0.2, 0.0)
        ekf.update_position(10 + rng.normal(0, 1.0), 20 + rng.normal(0, 1.0), np.eye(2), gate=False)
    assert ekf.x[0] == pytest.approx(10.0, abs=0.5)
    assert ekf.x[1] == pytest.approx(20.0, abs=0.5)
    assert ekf.position_std() < 1.0


def test_ekf_gate_rejects_outlier():
    ekf = PlanarEkf()
    ekf.initialize_position(0.0, 0.0, 1.0)
    ekf.initialize_heading(0.0, 0.01)
    res = ekf.update_position(50.0, 0.0, np.eye(2))
    assert not res.accepted and res.nis > 9.21
    assert ekf.x[0] == 0.0


def test_ekf_yaw_update_wraps():
    ekf = PlanarEkf()
    ekf.initialize_heading(math.radians(179.0), 0.01)
    ekf.update_yaw(math.radians(-179.0), 0.01, gate=False)
    # the estimate moves across +180, it must not jump towards 0
    assert abs(abs(math.degrees(ekf.x[4])) - 180.0) < 1.5


def _feed(loc: Localizer, t: float, x: float, y: float, yaw: float, gyro: float = 0.0,
          gnss: bool = True):
    loc.process_imu(ImuSample(t, yaw, 0.0025, gyro), t)
    if gnss:
        loc.process_gnss(GnssSample(t, x, y, 0, 0.25), t)


def test_localizer_states_initializing_ok_degraded_lost():
    p = LocalizerParams(lost_position_std_m=3.0)
    loc = Localizer(p)
    assert loc.estimate(0.0).state == LocState.INITIALIZING
    t = 0.0
    for _ in range(50):
        t += 0.2
        _feed(loc, t, 1.0, 2.0, 0.3)
    est = loc.estimate(t)
    assert est.state == LocState.OK and est.position_std < 0.6
    # GNSS dropout, IMU alive: dead reckoning -> DEGRADED, then LOST as uncertainty grows
    states = []
    for _ in range(300):
        t += 0.2
        _feed(loc, t, 0, 0, 0.3, gnss=False)
        states.append(loc.estimate(t).state)
    assert LocState.DEGRADED in states
    assert states[-1] == LocState.LOST
    assert any("GNSS stale" in r for r in loc.estimate(t).reasons)


def test_localizer_imu_silence_is_lost():
    loc = Localizer()
    t = 0.0
    for _ in range(20):
        t += 0.1
        _feed(loc, t, 0, 0, 0.0)
    loc.process_gnss(GnssSample(t + 0.5, 0, 0, 0, 0.25), t + 0.5)
    est = loc.estimate(t + 0.5)
    assert est.state == LocState.LOST and not est.imu_ok


def test_localizer_rejects_outlier_then_recovers_from_real_jump():
    loc = Localizer(LocalizerParams(jump_confirm_count=5))
    t = 0.0
    for _ in range(30):
        t += 0.2
        _feed(loc, t, 0.0, 0.0, 0.0)
    # single 40 m outlier is rejected
    t += 0.2
    loc.process_imu(ImuSample(t, 0.0, 0.0025, 0.0), t)
    assert not loc.process_gnss(GnssSample(t, 40.0, 0.0, 0, 0.25), t)
    assert loc.estimate(t).x == pytest.approx(0.0, abs=0.5)
    # a persistent, self-consistent offset is a real jump (e.g. datum or antenna change)
    accepted = []
    for _ in range(6):
        t += 0.2
        loc.process_imu(ImuSample(t, 0.0, 0.0025, 0.0), t)
        accepted.append(loc.process_gnss(GnssSample(t, 30.0, 0.0, 0, 0.25), t))
    assert loc.recoveries_total == 1 and any(accepted)
    assert loc.estimate(t).x == pytest.approx(30.0, abs=1.0)


def test_localizer_ignores_no_fix_and_stale_samples():
    loc = Localizer()
    assert not loc.process_gnss(GnssSample(1.0, 0, 0, -1, 1.0), 1.0)     # status NO_FIX
    assert not loc.process_gnss(GnssSample(1.0, 0, 0, 0, 1.0), 3.0)      # 2 s old
    assert not loc.process_imu(ImuSample(1.0, math.nan, math.nan, math.nan), 1.0)
