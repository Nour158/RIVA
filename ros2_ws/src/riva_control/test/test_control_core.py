"""Unit tests for P3 control cores (run without ROS: python -m pytest)."""
import math

import pytest

from riva_control.actuation import EscMap, MixerParams, RampLimiter, SpeedFeedforward, ThrustMap, mix
from riva_control.motion_controller import ControlInput, ControlMode, MotionController
from riva_control.pid import Pid, PidGains
from riva_control.safety_arbiter import ArbiterParams, MotorRequestIn, SafetyArbiter, Source


# ------------------------------------------------------------------ PID
def test_pid_proportional_and_saturation():
    pid = Pid(PidGains(kp=2.0, output_min=-1, output_max=1))
    assert pid.update(0.25, 0.05) == pytest.approx(0.5)
    assert pid.update(5.0, 0.05) == 1.0 and pid.last.saturated


def test_pid_anti_windup_limits_integrator_during_saturation():
    pid = Pid(PidGains(kp=1.0, ki=1.0, output_min=-1, output_max=1, integrator_limit=0.5))
    for _ in range(200):
        pid.update(3.0, 0.05)          # saturated: integrator must not keep growing
    assert pid.integral == pytest.approx(0.0, abs=1e-9)
    pid.update(0.1, 0.05)              # out of saturation: integrates again
    assert pid.integral > 0
    for _ in range(1000):
        pid.update(0.1, 0.05)
    assert pid.g.ki * pid.integral <= 0.5 + 1e-9


def test_pid_reset_and_derivative_on_measurement():
    pid = Pid(PidGains(kp=0.0, kd=1.0, derivative_filter_tau_s=0.0))
    pid.update(1.0, 0.1, measurement=0.0)
    out = pid.update(1.0, 0.1, measurement=0.1)      # measurement rising -> negative D
    assert out == pytest.approx(-1.0)
    assert pid.update(1.0, 0.1, measurement_rate=0.5) == pytest.approx(-0.5)
    pid.reset()
    assert pid.integral == 0 and pid.prev_measurement is None


def test_pid_rejects_invalid():
    with pytest.raises(ValueError):
        PidGains(kp=-1)
    with pytest.raises(ValueError):
        Pid(PidGains(kp=1)).update(float("nan"), 0.1)
    with pytest.raises(ValueError):
        Pid(PidGains(kp=1)).update(0.1, 0.0)


# ---------------------------------------------------------------- mixer
def test_mixer_directions():
    p = MixerParams()
    assert mix(0.5, 0.0, p) == (0.5, 0.5)
    left, right = mix(0.3, 0.2, p)          # positive yaw = turn left = more starboard thrust
    assert right > left


def test_mixer_yaw_priority_preserves_difference():
    left, right = mix(1.0, 0.4, MixerParams())
    assert right - left == pytest.approx(0.8) and max(left, right) <= 1.0


def test_mixer_forward_only_never_reverses():
    p = MixerParams(reversible=False)
    for surge in (0.0, 0.2, 0.8):
        for yaw in (-0.6, -0.1, 0.0, 0.3, 0.6):
            left, right = mix(surge, yaw, p)
            assert left >= 0.0 and right >= 0.0
    left, right = mix(0.0, 0.4, p)          # pure turn, forward-only: one side pushes
    assert right > 0 and left == pytest.approx(0.0)


def test_mixer_rejects_nan():
    with pytest.raises(ValueError):
        mix(float("nan"), 0.0, MixerParams())


# ------------------------------------------------------ actuation maps
def test_thrust_map_deadband_and_inverse():
    tm = ThrustMap()
    assert tm.thrust(0.0) == 0.0 and tm.thrust(0.04) == 0.0
    assert tm.thrust(1.0) == pytest.approx(15.7) and tm.thrust(-1.0) == pytest.approx(-11.0)
    for t in (1.0, 5.0, 15.7, -3.0):
        assert tm.thrust(tm.command_for(t)) == pytest.approx(t, abs=1e-9)
    with pytest.raises(ValueError):
        ThrustMap(commands=[0, 1], thrust_n=[5, 1])


def test_esc_map():
    esc = EscMap()
    assert esc.pulse(0.0) == 1500 and esc.pulse(1.0) == 1900 and esc.pulse(-1.0) == 1100
    assert esc.pulse(float("nan")) == 1500
    assert EscMap(reversible=False).pulse(-0.5) == 1500


def test_feedforward_drag_balance():
    ff = SpeedFeedforward()
    tm = ThrustMap()
    cmd = ff.surge_command(0.4, tm)
    drag = 2.0 * 0.4 + 83.6 * 0.16
    assert 2 * tm.thrust(cmd) == pytest.approx(drag, rel=1e-6)
    assert ff.surge_command(0.0, tm) == 0.0


def test_ramp_limits():
    r = RampLimiter(rise_per_s=0.5, fall_per_s=1.0)
    assert r.step(1.0, 0.1) == pytest.approx(0.05)
    for _ in range(30):
        r.step(1.0, 0.1)
    assert r.value == pytest.approx(1.0)
    assert r.step(-1.0, 0.1) == pytest.approx(0.9)   # reversing uses the faster fall rate


# ------------------------------------------------- motion controller
def _ctrl_at(yaw, sp, now=0.0, speed=0.3, gyro=0.0):
    mc = MotionController()
    mc.set_yaw(yaw, now)
    mc.set_gyro(gyro, now)
    mc.set_command(ControlInput(now, ControlMode.HEADING, heading=sp, speed=speed))
    return mc, mc.step(now)


def test_heading_left_and_right_turns():
    _, out = _ctrl_at(0.0, math.radians(45))
    assert out.right > out.left                    # turn left
    _, out = _ctrl_at(0.0, math.radians(-45))
    assert out.left > out.right                    # turn right


def test_heading_wraps_across_180():
    _, out = _ctrl_at(math.radians(170), math.radians(-170))
    assert out.heading_error == pytest.approx(math.radians(20))
    assert out.right > out.left                    # short way is to the left


def test_command_timeout_gives_neutral():
    mc, out = _ctrl_at(0.0, 0.5, now=0.0)
    assert out.valid
    mc.set_yaw(0.0, 1.0)
    mc.set_gyro(0.0, 1.0)
    out = mc.step(1.0)                             # command 1.0 s old > 0.5 s timeout
    assert not out.valid and out.left == 0.0 and out.right == 0.0
    assert "stale" in out.diagnostics["reason"]


def test_stale_heading_gives_neutral():
    mc = MotionController()
    mc.set_yaw(0.0, 0.0)
    mc.set_command(ControlInput(1.0, ControlMode.HEADING, heading=0.0, speed=0.3))
    assert not mc.step(1.0).valid


def test_hold_and_invalid_commands():
    mc = MotionController()
    mc.set_command(ControlInput(0.0, ControlMode.HOLD))
    assert not mc.step(0.0).valid
    with pytest.raises(ValueError):
        mc.set_command(ControlInput(0.0, ControlMode.HEADING, heading=float("nan")))
    with pytest.raises(ValueError):
        mc.set_command(ControlInput(0.0, ControlMode.RATE, speed=-0.1))


def test_rate_mode_turns_and_saturates():
    mc = MotionController()
    mc.set_gyro(0.0, 0.0)
    mc.set_command(ControlInput(0.0, ControlMode.RATE, speed=0.4, yaw_rate=5.0))
    out = mc.step(0.0)
    assert out.right > out.left and abs(out.yaw_cmd) <= 0.6 + 1e-9


# ------------------------------------------------------ safety arbiter
def _arb(**kw):
    return SafetyArbiter(ArbiterParams(**kw))


def test_arbiter_neutral_without_sources_and_ramps_auto():
    a = _arb()
    assert a.step(0.0).source == Source.NEUTRAL
    a.on_heartbeat(0.0)
    a.on_auto(MotorRequestIn(0.0, True, 1.0, 1.0))
    out = a.step(0.02)
    assert out.source == Source.AUTO and 0.0 < out.left < 0.1   # ramp-limited


def test_arbiter_stale_auto_goes_neutral_immediately():
    a = _arb()
    a.on_heartbeat(0.0)
    a.on_auto(MotorRequestIn(0.0, True, 0.5, 0.5))
    for k in range(1, 25):
        a.on_heartbeat(k * 0.02)
        a.step(k * 0.02)
    a.on_heartbeat(0.6)
    out = a.step(0.6)            # auto request now 0.6 s old (> 0.5 s)
    assert out.source == Source.NEUTRAL and out.left == 0.0 and out.left_us == 1500
    assert out.auto_stale


def test_arbiter_heartbeat_loss():
    a = _arb()
    a.on_heartbeat(0.0)
    a.on_auto(MotorRequestIn(1.5, True, 0.5, 0.5))
    out = a.step(1.5)
    assert out.source == Source.NEUTRAL and out.heartbeat_lost


def test_arbiter_manual_has_priority():
    a = _arb()
    a.on_heartbeat(0.0)
    a.on_auto(MotorRequestIn(0.0, True, 0.5, 0.5))
    a.on_manual(MotorRequestIn(0.0, True, -0.3, 0.3))
    out = a.step(0.0)
    assert out.source == Source.MANUAL and out.manual_active


def test_arbiter_estop_latch_and_reset_rules():
    a = _arb()
    a.on_heartbeat(0.0)
    a.on_manual(MotorRequestIn(0.0, True, 0.5, 0.5))
    a.trigger_estop("test")
    out = a.step(0.0)
    assert out.source == Source.ESTOP and out.left == 0.0 and out.estop_latched
    ok, why = a.reset_estop(0.1)
    assert not ok and "manual" in why                  # still commanding motion
    a.on_manual(MotorRequestIn(0.2, True, 0.0, 0.0))
    assert a.reset_estop(0.2)[0]
    a.on_hardware_estop(True)
    assert a.step(0.3).source == Source.ESTOP
    assert not a.reset_estop(0.3)[0]


def test_arbiter_sanitizes_nan_and_range():
    a = _arb(require_heartbeat=False)
    a.on_auto(MotorRequestIn(0.0, True, float("nan"), 0.2))
    assert a.step(0.0).source == Source.NEUTRAL
    a.on_auto(MotorRequestIn(0.1, True, 5.0, -5.0))
    for k in range(100):
        out = a.step(0.1 + k * 0.004)
        a.on_auto(MotorRequestIn(0.1 + k * 0.004, True, 5.0, -5.0))
    assert out.left <= 1.0 and out.right >= -1.0
