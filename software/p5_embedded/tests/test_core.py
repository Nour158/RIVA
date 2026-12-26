from core import *

import unittest
from dataclasses import replace

class TestP5(unittest.TestCase):
    def setUp(self):
        self.clock, self.mcu, self.link = new_system()

    def send(self, kind, data=None, source="system", **kw):
        return self.link.send(kind, data, source, **kw)

    def motor(self, left=0.5, right=0.5, source="autonomous"):
        return self.send("propulsion", {"left": left, "right": right}, source)

    def safe(self):
        o = self.mcu.o
        self.assertEqual((o.left, o.right, o.conveyor, o.left_wing, o.right_wing), (0,0,0,0,0))
        self.assertEqual((o.left_lock, o.right_lock), ("OFF","OFF"))
        self.assertEqual(o.left_esc_mock, self.mcu.cfg.mock_esc_neutral)
        self.assertEqual(o.right_esc_mock, self.mcu.cfg.mock_esc_neutral)

    def advance(self, ms, heartbeat=False):
        self.clock.advance(ms)
        self.mcu.tick()
        if heartbeat:
            self.assertTrue(self.send("heartbeat")["accepted"])

    def test_01_disarmed_startup(self):
        self.safe()
        self.assertFalse(self.mcu.armed)
        self.assertEqual(self.motor()["reason"], "NOT_ARMED")
        self.assertEqual(self.send("arm")["reason"], "NO_HEARTBEAT")

    def test_02_valid_command_and_local_limit(self):
        arm(self.link)
        self.assertTrue(self.motor(1, -0.9)["accepted"])
        self.assertEqual((self.mcu.o.left, self.mcu.o.right), (0.65, -0.65))
        self.assertEqual((self.mcu.o.left_esc_mock, self.mcu.o.right_esc_mock), (650,-650))

    def test_03_invalid_command(self):
        self.assertEqual(self.send("unknown")["reason"], "UNKNOWN_COMMAND")
        self.assertEqual(self.send("heartbeat", {"wrong": True})["reason"], "DATA")

    def test_04_out_of_range_and_bool(self):
        arm(self.link)
        for value in (1.01, -2, True, "0.2"):
            self.assertEqual(self.motor(value, 0)["reason"], "RANGE")
        self.safe()

    def test_05_corrupted_crc(self):
        msg = self.link.frame("heartbeat")
        env = json.loads(msg)
        env["crc32"] = "deadbeef"
        reply, = self.link.write(canonical(env) + b"\n")
        self.assertEqual(decode_frame(reply)["reason"], "CRC")
        self.assertIsNone(self.mcu.heartbeat_at)

    def test_06_duplicate_sequence(self):
        msg = self.link.frame("heartbeat")
        self.assertTrue(decode_frame(self.link.write(msg)[0])["accepted"])
        self.assertEqual(decode_frame(self.link.write(msg)[0])["reason"], "DUPLICATE_OR_OLD_SEQUENCE")

    def test_07_missing_heartbeat(self):
        arm(self.link)
        self.motor()
        self.advance(1000)
        self.assertIn("WATCHDOG", self.mcu.faults)
        self.assertFalse(self.mcu.armed)
        self.safe()
        self.send("heartbeat")
        self.assertEqual(self.send("arm")["reason"], "FAULT_LATCHED")

    def test_08_stale_and_future_command(self):
        self.advance(600)
        for timestamp in (0, 601):
            self.assertEqual(self.send("heartbeat", timestamp_ms=timestamp)["reason"], "STALE_OR_FUTURE")

    def test_09_wing_motion_timeout(self):
        arm(self.link)
        self.send("wings", {"action":"open"}, "autonomous")
        for _ in range(3):
            self.advance(500, heartbeat=True)
        self.assertIn("WING_MOTION_TIMEOUT", self.mcu.faults)
        self.safe()

    def test_10_conflicting_switches(self):
        arm(self.link)
        self.mcu.s.left_wing.is_open = True
        self.mcu.tick()
        self.assertIn("WING_SWITCH_CONFLICT", self.mcu.faults)
        self.safe()

    def test_11_failed_wing_lock(self):
        arm(self.link)
        self.send("wings", {"action":"open"}, "autonomous")
        for w in (self.mcu.s.left_wing, self.mcu.s.right_wing):
            w.is_open, w.is_closed = True, False
        self.mcu.tick()
        self.assertEqual(self.mcu.wing_state, "LOCKING")
        self.advance(500)
        self.assertIn("WING_LOCK_TIMEOUT", self.mcu.faults)
        self.safe()

    def test_12_successful_wing_open_and_close(self):
        arm(self.link)
        simulate_wings_open(self.mcu, self.link)
        self.assertEqual(self.mcu.o.left_wing, 0)
        self.assertTrue(self.send("wings", {"action":"close"}, "autonomous")["accepted"])
        self.assertEqual(self.mcu.o.left_lock, "UNLOCK")
        self.assertEqual(self.mcu.o.left_wing, 0)
        for w in (self.mcu.s.left_wing, self.mcu.s.right_wing):
            w.locked = False
        self.mcu.tick()
        self.assertEqual(self.mcu.o.left_wing, -1)
        self.mcu.s.left_wing.is_open, self.mcu.s.left_wing.is_closed = False, True
        self.mcu.tick()
        self.assertEqual((self.mcu.o.left_wing, self.mcu.o.right_wing), (0,-1))
        self.mcu.s.right_wing.is_open, self.mcu.s.right_wing.is_closed = False, True
        self.mcu.tick()
        self.assertEqual(self.mcu.wing_state, "CLOSED")
        self.safe()

    def start_conveyor(self):
        arm(self.link)
        simulate_wings_open(self.mcu, self.link)
        self.assertTrue(self.send("conveyor", {"speed":0.6}, "autonomous")["accepted"])

    def test_13_conveyor_jam_bounded_pause(self):
        self.start_conveyor()
        self.mcu.s.conveyor_a = 3.5
        self.mcu.tick()
        self.advance(150)
        self.assertEqual(self.mcu.conveyor_state, "RECOVERY")
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertEqual(self.mcu.jam_retries, 1)
        self.mcu.s.conveyor_a = 0.5
        self.advance(200)
        self.assertEqual(self.mcu.conveyor_state, "RUNNING")
        self.assertEqual(self.mcu.o.conveyor, 0.6)

    def test_14_exhausted_recovery_attempts(self):
        self.start_conveyor()
        self.mcu.s.conveyor_a = 3.5
        for i in range(3):
            self.send("conveyor", {"speed":0.6}, "autonomous")
            self.mcu.tick()
            # Keep the heartbeat/lease alive to isolate persistent-jam behavior.
            self.advance(150, heartbeat=True)
            if i < 2:
                self.assertEqual(self.mcu.conveyor_state, "RECOVERY")
                self.advance(200, heartbeat=True)
        self.assertEqual(self.mcu.conveyor_state, "JAM_LOCKOUT")
        self.assertEqual(self.mcu.jam_retries, 2)
        self.assertIn("CONVEYOR_JAM_LOCKOUT", self.mcu.faults)
        self.safe()

    def test_15_full_bin(self):
        self.start_conveyor()
        self.mcu.s.bin_full = True
        self.mcu.tick()
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertEqual(self.send("conveyor", {"speed":0.6}, "autonomous")["reason"], "BIN_FULL")
        self.mcu.s.bin_full = False
        self.mcu.tick()
        self.assertEqual(self.mcu.o.conveyor, 0)

    def test_16_low_battery(self):
        arm(self.link)
        self.motor()
        self.mcu.s.battery_v = 10.9
        self.mcu.tick()
        self.assertIn("BATTERY_CRITICAL", self.mcu.faults)
        self.safe()

    def test_17_leak(self):
        arm(self.link)
        self.motor()
        self.mcu.s.leak = True
        self.mcu.tick()
        self.assertIn("LEAK", self.mcu.faults)
        self.safe()

    def test_18_emergency_stop(self):
        self.start_conveyor()
        self.motor()
        self.mcu.s.estop = True
        self.mcu.tick()
        self.assertIn("ESTOP", self.mcu.faults)
        self.safe()

    def test_19_manual_override(self):
        arm(self.link)
        self.motor()
        self.assertTrue(self.send("set_mode", {"mode":"manual"})["accepted"])
        self.safe()
        self.assertEqual(self.motor()["reason"], "MODE_REJECTED")
        self.assertTrue(self.motor(0.3,0.3,"manual")["accepted"])
        self.mcu.s.leak = True
        self.mcu.tick()
        self.safe()
        self.assertEqual(self.motor(0.3,0.3,"manual")["reason"], "NOT_ARMED")

    def test_20_safe_reset(self):
        arm(self.link)
        self.mcu.s.estop = True
        self.mcu.tick()
        self.assertEqual(self.send("reset")["reason"], "FAULT_STILL_PRESENT")
        self.mcu.s.estop = False
        self.assertTrue(self.send("reset")["accepted"])
        self.assertFalse(self.mcu.armed)
        self.safe()
        self.assertEqual(self.motor()["reason"], "NOT_ARMED")
        self.assertTrue(self.send("arm")["accepted"])
        self.safe()
        self.assertTrue(self.motor()["accepted"])

    def test_21_propulsion_command_timeout(self):
        arm(self.link)
        self.motor()
        self.advance(400)
        self.assertTrue(self.mcu.armed)
        self.safe()

    def test_22_forward_only(self):
        _, mcu, link = new_system(replace(Config(), reversible_propulsion=False))
        arm(link)
        self.assertEqual(link.send("propulsion", {"left":-0.2, "right":0.4},"autonomous")["reason"], "FORWARD_ONLY")
        self.assertEqual(mcu.o.left, 0)

    def test_23_reconnect_rejects_old_session(self):
        arm(self.link)
        self.motor()
        frame = self.link.frame("heartbeat")
        self.link.close()
        self.safe()
        self.link.reconnect()
        self.assertEqual(decode_frame(self.link.write(frame)[0])["reason"], "SESSION")
        self.send("heartbeat")
        self.assertEqual(self.send("arm")["reason"], "FAULT_LATCHED")
        self.assertTrue(self.send("reset")["accepted"])
        self.assertTrue(self.send("arm")["accepted"])
        self.safe()

    def test_24_serial_fragmentation_and_multiple_frames(self):
        one = self.link.frame("heartbeat")
        two = self.link.frame("status")
        self.assertEqual(self.link.write(one[:7]), [])
        replies = self.link.write(one[7:] + two)
        self.assertEqual(len(replies), 2)
        self.assertTrue(all(decode_frame(r)["accepted"] for r in replies))

    def test_25_malformed_and_oversized_frame(self):
        self.assertEqual(decode_frame(self.link.write(b"not json\n")[0])["reason"], "MALFORMED")
        self.assertEqual(decode_frame(self.link.write(b"x"*5000+b"\n")[0])["reason"], "FRAME_TOO_LARGE")
        self.assertTrue(self.send("heartbeat")["accepted"])

    def test_26_overcurrent_and_driver_fault(self):
        arm(self.link)
        self.motor()
        self.mcu.s.left_thruster_a = 16
        self.mcu.s.driver_fault = True
        self.mcu.tick()
        self.assertTrue({"THRUSTER_OVERCURRENT","DRIVER_FAULT"} <= self.mcu.faults)
        self.safe()

    def test_27_wings_not_ready_interlock(self):
        arm(self.link)
        self.assertEqual(self.send("conveyor", {"speed":1}, "autonomous")["reason"], "WINGS_NOT_READY")
        self.safe()

    def test_28_reverse_only_if_supported(self):
        clock, mcu, link = new_system(replace(Config(), reverse_recovery_supported=True))
        arm(link)
        simulate_wings_open(mcu, link)
        link.send("conveyor", {"speed":0.6}, "autonomous")
        mcu.s.conveyor_a = 3.5
        mcu.tick()
        clock.advance(150)
        mcu.tick()
        self.assertEqual(mcu.o.conveyor, -mcu.cfg.recovery_speed)

    def test_29_conveyor_command_timeout(self):
        self.start_conveyor()
        self.advance(700)
        self.assertEqual(self.mcu.o.conveyor,0)
        self.assertTrue(self.mcu.armed)

    def test_30_unlock_timeout(self):
        arm(self.link)
        simulate_wings_open(self.mcu, self.link)
        self.send("wings", {"action":"close"}, "autonomous")
        self.advance(500)
        self.assertIn("WING_UNLOCK_TIMEOUT", self.mcu.faults)
        self.safe()

    def test_31_disarm_neutral_shutdown(self):
        self.start_conveyor()
        self.motor()
        self.assertTrue(self.send("disarm")["accepted"])
        self.safe()
        self.assertFalse(self.mcu.armed)

    def test_32_hard_conveyor_overcurrent(self):
        self.start_conveyor()
        self.mcu.s.conveyor_a = 7.1
        self.mcu.tick()
        self.assertIn("CONVEYOR_OVERCURRENT", self.mcu.faults)
        self.safe()

    def test_33_wrong_version(self):
        self.assertEqual(self.send("heartbeat", version=2)["reason"], "VERSION")

    def test_34_lock_loss(self):
        self.start_conveyor()
        self.mcu.s.right_wing.locked = False
        self.mcu.tick()
        self.assertIn("WING_LOCK_LOST", self.mcu.faults)
        self.safe()

    def test_35_no_auto_restart_after_disconnect(self):
        arm(self.link)
        self.link.close()
        self.link.reconnect()
        self.send("heartbeat")
        self.assertFalse(self.mcu.armed)
        self.assertEqual(self.motor()["reason"], "NOT_ARMED")
        self.safe()

    def test_36_wing_stop_and_current_fault(self):
        arm(self.link)
        self.send("wings", {"action":"open"}, "autonomous")
        self.assertEqual(self.mcu.o.left_wing, 1)
        self.send("wings", {"action":"stop"}, "autonomous")
        self.assertEqual(self.mcu.o.left_wing, 0)
        self.mcu.s.left_wing.current_a = 4.1
        self.mcu.tick()
        self.assertIn("WING_OVERCURRENT", self.mcu.faults)
        self.safe()

    def test_37_close_stops_conveyor_before_unlock(self):
        self.start_conveyor()
        self.send("wings", {"action":"close"}, "autonomous")
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertEqual(self.mcu.o.left_lock, "UNLOCK")

    def test_38_stale_session_fault_reset_requires_heartbeats(self):
        arm(self.link)
        self.link.close()
        self.link.reconnect()
        self.assertEqual(self.send("reset")["reason"], "NO_HEARTBEAT")
        self.safe()

    def test_39_huge_numeric_value_rejected(self):
        arm(self.link)
        self.assertEqual(self.motor(10**1000, 0)["reason"], "RANGE")
        self.safe()

    def test_40_repeated_wing_commands_cannot_extend_timeout(self):
        arm(self.link)
        self.send("wings", {"action":"open"}, "autonomous")
        for _ in range(3):
            self.advance(500, heartbeat=True)
            if self.mcu.armed:
                self.send("wings", {"action":"open"}, "autonomous")
        self.assertIn("WING_MOTION_TIMEOUT", self.mcu.faults)
        self.safe()


class TestP5EdgeCases(unittest.TestCase):
    """Independent review regressions. Each test creates a fresh MCU."""
    def setUp(self):
        self.clock, self.mcu, self.link = new_system()

    def send(self, kind, data=None, source="system", **kw):
        return self.link.send(kind, data, source, **kw)

    def motor(self):
        return self.send("propulsion", {"left": 0.5, "right": 0.4}, "autonomous")

    def safe(self):
        o = self.mcu.o
        self.assertEqual((o.left, o.right, o.conveyor, o.left_wing, o.right_wing), (0,0,0,0,0))
        self.assertEqual((o.left_lock, o.right_lock), ("OFF","OFF"))
        self.assertEqual((o.left_esc_mock, o.right_esc_mock),
                         (self.mcu.cfg.mock_esc_neutral,) * 2)

    def assert_fault(self, code):
        self.assertFalse(self.mcu.armed)
        self.assertIn(code, self.mcu.faults)
        self.safe()

    def assert_quality(self, ack, name, expected):
        q = ack["status"]["sensor_quality"][name]
        self.assertEqual(q["quality"], expected)
        self.assertEqual(q["valid"], expected == "VALID")
        if expected != "VALID":
            value = ack["status"]["sensors"]
            for part in name.split("."):
                value = value[part]
            self.assertIsNone(value)
            self.assertFalse(ack["status"]["sensors_valid"])

    def open_ready(self):
        arm(self.link)
        simulate_wings_open(self.mcu, self.link)

    def run_conveyor(self):
        self.open_ready()
        self.assertTrue(self.send("conveyor", {"speed":0.6}, "autonomous")["accepted"])
        self.assertEqual(self.mcu.o.conveyor, 0.6)

    def test_41_nan_battery_safe_serial(self):
        arm(self.link)
        self.motor()
        self.mcu.s.battery_v = float("nan")
        ack = self.send("status")
        self.assertTrue(ack["accepted"])
        self.assert_fault("INVALID_BATTERY")
        self.assert_quality(ack, "battery_v", "NON_FINITE")
        self.assertEqual(self.motor()["reason"], "NOT_ARMED")
        self.assertEqual(self.send("reset")["reason"], "FAULT_STILL_PRESENT")

    def test_42_infinite_currents_safe_serial(self):
        for channel in CURRENT_CHANNELS:
            for value in (float("inf"), float("-inf"), float("nan")):
                with self.subTest(channel=channel, value=value):
                    self.setUp()
                    arm(self.link)
                    self.motor()
                    self.mcu.set_sensor(channel, value)
                    ack = self.send("status")
                    self.assert_fault("INVALID_CURRENT")
                    self.assert_quality(ack, channel, "NON_FINITE")

    def test_43_json_telemetry_multiple_bad_values(self):
        arm(self.link)
        self.mcu.s.battery_v = float("nan")
        self.mcu.s.left_thruster_a = float("inf")
        self.mcu.s.bin_full = {"arbitrary": object()}
        raw, = self.link.write(self.link.frame("status"))
        # Parse in strict JSON mode; decode_frame additionally verifies CRC.
        env = json.loads(raw, parse_constant=_reject_non_json_constant)
        self.assertEqual(env["payload"], decode_frame(raw))
        self.assertLessEqual(len(raw), self.link.MAX_FRAME)
        ack = env["payload"]
        self.assertTrue(ack["accepted"])
        for channel, quality in (("battery_v","NON_FINITE"),
                                 ("left_thruster_a","NON_FINITE"),
                                 ("bin_full","INVALID_TYPE")):
            self.assert_quality(ack, channel, quality)
        self.assert_fault("INVALID_BATTERY")

    def test_44_invalid_estop(self):
        arm(self.link)
        self.motor()
        self.mcu.s.estop = None
        ack = self.send("status")
        self.assert_fault("INVALID_ESTOP")
        self.assert_quality(ack, "estop", "UNKNOWN")

    def test_45_invalid_leak(self):
        arm(self.link)
        self.motor()
        self.mcu.s.leak = None
        ack = self.send("status")
        self.assert_fault("INVALID_LEAK")
        self.assert_quality(ack, "leak", "UNKNOWN")

    def test_46_invalid_driver_fault(self):
        arm(self.link)
        self.motor()
        self.mcu.s.driver_fault = None
        ack = self.send("status")
        self.assert_fault("INVALID_DRIVER_FAULT")
        self.assert_quality(ack, "driver_fault", "UNKNOWN")

    def test_47_strict_boolean_types(self):
        for channel, code in (("estop", "INVALID_ESTOP"), ("leak", "INVALID_LEAK"),
                              ("driver_fault", "INVALID_DRIVER_FAULT")):
            for value in (0, 1, 0.0, "false", [], {}):
                with self.subTest(channel=channel, value=value):
                    self.setUp()
                    arm(self.link)
                    self.motor()
                    self.mcu.set_sensor(channel, value)
                    ack = self.send("status")
                    self.assert_fault(code)
                    self.assert_quality(ack, channel, "INVALID_TYPE")

    def test_48_invalid_wing_limit_switches(self):
        for side in ("left_wing", "right_wing"):
            for key in ("is_open", "is_closed"):
                with self.subTest(side=side,key=key):
                    self.setUp()
                    arm(self.link)
                    self.send("wings", {"action":"open"}, "autonomous")
                    name = side + "." + key
                    self.mcu.set_sensor(name, None)
                    ack = self.send("status")
                    self.assert_fault("INVALID_WING_FEEDBACK")
                    self.assertEqual(self.mcu.wing_state, "FAULT")
                    self.assert_quality(ack, name, "UNKNOWN")

    def test_49_invalid_wing_mechanical_lock(self):
        for side in ("left_wing", "right_wing"):
            for value in (None, 0, "false"):
                with self.subTest(side=side,value=value):
                    self.setUp()
                    self.run_conveyor()
                    name = side + ".locked"
                    self.mcu.set_sensor(name, value)
                    ack = self.send("status")
                    self.assert_fault("INVALID_WING_FEEDBACK")
                    self.assertEqual(self.mcu.wing_state, "FAULT")
                    self.assert_quality(ack, name, "UNKNOWN" if value is None else "INVALID_TYPE")

    def test_50_missing_wing_sensor_group(self):
        arm(self.link)
        self.mcu.s.left_wing = None
        ack = self.send("status")
        self.assert_fault("INVALID_WING_FEEDBACK")
        self.assertIn("INVALID_CURRENT", self.mcu.faults)
        self.assert_quality(ack, "left_wing.is_open", "UNKNOWN")
        self.assert_quality(ack, "left_wing.current_a", "UNKNOWN")

    def test_51_unknown_bin_before_start(self):
        self.open_ready()
        self.mcu.s.bin_full = None
        ack = self.send("conveyor", {"speed":0.6}, "autonomous")
        self.assertFalse(ack["accepted"])
        self.assertEqual(ack["reason"], "BIN_SENSOR_INVALID")
        self.assertEqual(ack["status"]["conveyor_interlock"], "BIN_SENSOR_INVALID")
        self.assert_quality(ack, "bin_full", "UNKNOWN")
        self.assertTrue(self.mcu.armed)
        self.safe()

    def test_52_bin_invalid_during_operation(self):
        self.run_conveyor()
        self.mcu.s.bin_full = 0
        ack = self.send("status")
        self.assert_quality(ack, "bin_full", "INVALID_TYPE")
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertEqual(self.mcu.conveyor_state, "STOPPED")
        self.assertIsNone(self.mcu.conveyor_at)
        self.assertEqual(self.mcu.conveyor_request, 0)
        self.assertTrue(any(e["event"] == "CONVEYOR_INTERLOCK" and
                            e["detail"] == "BIN_SENSOR_INVALID" for e in self.mcu.events))

    def test_53_no_auto_restart_after_bin_recovery(self):
        self.run_conveyor()
        self.mcu.s.bin_full = None
        self.mcu.tick()
        self.mcu.s.bin_full = False
        self.clock.advance(200)
        ack = self.send("status")
        self.assert_quality(ack, "bin_full", "VALID")
        self.assertIsNone(ack["status"]["conveyor_interlock"])
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertTrue(self.send("conveyor", {"speed":0.6}, "autonomous")["accepted"])
        self.assertEqual(self.mcu.o.conveyor, 0.6)

    def test_54_bin_invalid_cancels_jam_recovery(self):
        self.run_conveyor()
        self.mcu.s.conveyor_a = 3.5
        self.mcu.tick()
        self.clock.advance(self.mcu.cfg.jam_detect_ms)
        self.mcu.tick()
        self.assertEqual(self.mcu.conveyor_state, "RECOVERY")
        self.mcu.s.bin_full = None
        self.mcu.tick()
        self.assertIsNone(self.mcu.recovery_until)
        self.mcu.s.bin_full = False
        self.mcu.s.conveyor_a = 0
        self.clock.advance(self.mcu.cfg.recovery_ms)
        self.mcu.tick()
        self.assertEqual(self.mcu.conveyor_state, "STOPPED")
        self.assertEqual(self.mcu.o.conveyor, 0)

    def _phase(self, phase):
        """Start the precise phase at t=0 and return feedback function, success/fault."""
        arm(self.link)
        def reach(opened):
            for w in (self.mcu.s.left_wing, self.mcu.s.right_wing):
                w.is_open, w.is_closed = opened, not opened
        def locked(value):
            for w in (self.mcu.s.left_wing, self.mcu.s.right_wing):
                w.locked = value
        if phase == "OPENING":
            self.send("wings", {"action":"open"}, "autonomous")
            result = (lambda: reach(True), "LOCKING", "WING_MOTION_TIMEOUT")
        elif phase == "CLOSING":
            simulate_wings_open(self.mcu, self.link)
            self.send("wings", {"action":"close"}, "autonomous")
            locked(False)
            self.mcu.tick()
            result = (lambda: reach(False), "CLOSED", "WING_MOTION_TIMEOUT")
        elif phase == "LOCKING":
            self.send("wings", {"action":"open"}, "autonomous")
            reach(True)
            self.mcu.tick()
            result = (lambda: locked(True), "OPEN_LOCKED", "WING_LOCK_TIMEOUT")
        elif phase == "UNLOCKING_CLOSE":
            simulate_wings_open(self.mcu, self.link)
            self.send("wings", {"action":"close"}, "autonomous")
            result = (lambda: locked(False), "CLOSING", "WING_UNLOCK_TIMEOUT")
        elif phase == "UNLOCKING_OPEN":
            # A partially locked, physically open wing needs unlocking first.
            self.mcu.s.left_wing.is_closed = False
            self.mcu.s.left_wing.is_open = True
            self.mcu.s.left_wing.locked = True
            self.send("wings", {"action":"open"}, "autonomous")
            result = (lambda: locked(False), "OPENING", "WING_UNLOCK_TIMEOUT")
        else:
            raise ValueError(phase)
        self.assertEqual(self.mcu.wing_state, phase)
        return result

    def _deadline_cases(self, phase):
        for offset in (-1, 0, 1):
            with self.subTest(phase=phase, offset=offset):
                self.setUp()
                feedback, success, fault = self._phase(phase)
                deadline = self.mcu.wing_deadline
                target = deadline + offset
                # Keep heartbeat fresh without ticking through the phase deadline.
                while target - self.clock.now_ms > 400:
                    self.clock.advance(400)
                    self.assertTrue(self.send("heartbeat")["accepted"])
                self.clock.advance(target - self.clock.now_ms)
                feedback()
                self.mcu.tick()
                if offset < 0:
                    self.assertTrue(self.mcu.armed)
                    self.assertFalse(self.mcu.faults)
                    self.assertEqual(self.mcu.wing_state, success)
                else:
                    self.assert_fault(fault)
                    self.assertEqual(self.mcu.wing_state, "FAULT")
                    self.assertIsNone(self.mcu.wing_deadline)

    def test_55_opening_deadline_before_at_after(self):
        self._deadline_cases("OPENING")

    def test_56_closing_deadline_before_at_after(self):
        self._deadline_cases("CLOSING")

    def test_57_locking_deadline_before_at_after(self):
        self._deadline_cases("LOCKING")

    def test_58_unlock_close_deadline_before_at_after(self):
        self._deadline_cases("UNLOCKING_CLOSE")

    def test_59_unlock_open_deadline_before_at_after(self):
        self._deadline_cases("UNLOCKING_OPEN")

    def test_60_stale_critical_sensor_all_channels(self):
        for channel in SENSOR_CHANNELS:
            if channel == "bin_full":
                continue
            with self.subTest(channel=channel):
                self.setUp()
                arm(self.link)
                self.motor()
                self.mcu.set_sensor(channel, self.mcu._raw_sensor(channel))
                self.clock.advance(self.mcu.cfg.sensor_timeout_ms - 1)
                self.assert_quality(self.send("status"), channel, "VALID")
                self.assertTrue(self.mcu.armed)
                self.clock.advance(1)
                ack = self.send("status")
                self.assert_fault("STALE_CRITICAL_SENSOR")
                self.assert_quality(ack, channel, "STALE")

    def test_61_fresh_updates_keep_channel_valid(self):
        arm(self.link)
        self.mcu.set_sensor("estop", False)
        for _ in range(6):
            self.clock.advance(self.mcu.cfg.sensor_timeout_ms - 1)
            self.mcu.set_sensor("estop", False)
            self.send("heartbeat")
            self.assert_quality(self.send("status"), "estop", "VALID")
            self.assertTrue(self.mcu.armed)

    def test_62_invalid_timestamp_and_declared_validity(self):
        for kwargs, quality in (({"timestamp_ms":None}, "INVALID_TIMESTAMP"),
                               ({"timestamp_ms":1}, "INVALID_TIMESTAMP"),
                               ({"timestamp_ms":True}, "INVALID_TIMESTAMP"),
                               ({"valid":False}, "DECLARED_INVALID"),
                               ({"valid":1}, "DECLARED_INVALID")):
            with self.subTest(kwargs=kwargs):
                self.setUp()
                arm(self.link)
                self.mcu.set_sensor("leak", False, **kwargs)
                ack = self.send("status")
                self.assert_quality(ack, "leak", quality)
                self.assert_fault("INVALID_LEAK")

    def test_63_stale_bin_cancels_conveyor_and_needs_new_request(self):
        self.run_conveyor()
        self.mcu.set_sensor("bin_full", False)
        self.clock.advance(self.mcu.cfg.sensor_timeout_ms)
        ack = self.send("status")
        self.assert_quality(ack, "bin_full", "STALE")
        self.assertEqual(ack["status"]["conveyor_interlock"], "BIN_SENSOR_INVALID")
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertTrue(self.mcu.armed)
        self.assertEqual(self.send("conveyor", {"speed":0.6}, "autonomous")["reason"],
                         "BIN_SENSOR_INVALID")
        self.mcu.set_sensor("bin_full", False)
        self.mcu.tick()
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.assertTrue(self.send("conveyor", {"speed":0.6}, "autonomous")["accepted"])

    def test_64_critical_recovery_requires_reset_rearm_new_request(self):
        self.run_conveyor()
        self.motor()
        self.mcu.set_sensor("estop", None)
        self.mcu.tick()
        self.assert_fault("INVALID_ESTOP")
        self.mcu.set_sensor("estop", False)
        self.mcu.tick()
        self.assertFalse(self.mcu.armed)
        self.safe()
        self.assertEqual(self.send("arm")["reason"], "FAULT_LATCHED")
        self.assertTrue(self.send("reset")["accepted"])
        self.assertFalse(self.mcu.armed)
        self.safe()
        self.assertTrue(self.send("arm")["accepted"])
        self.safe()
        self.assertTrue(self.motor()["accepted"])

    def test_65_malformed_transport_during_sensor_fault(self):
        arm(self.link)
        self.mcu.s.battery_v = float("nan")
        for raw in (b"bad\n", b'{"payload":NaN,"crc32":"00000000"}\n',
                    b'{"payload":{"a":1e999},"crc32":"00000000"}\n',
                    b'{"payload":{},"payload":{},"crc32":"00000000"}\n',
                    b"\xff\n", b"["*1500+b"]"*1500+b"\n", b"x"*5000+b"\n",
                    None, "not bytes"):
            with self.subTest(raw_type=type(raw).__name__):
                reply, = self.link.write(raw)
                ack = decode_frame(reply)
                self.assertFalse(ack["accepted"])
                self.assert_quality(ack, "battery_v", "NON_FINITE")
                self.assert_fault("INVALID_BATTERY")
        self.assertTrue(self.send("status")["accepted"])

    def test_66_large_finite_measurements_fit_frame(self):
        for channel in CURRENT_CHANNELS + ("battery_v",):
            self.mcu.set_sensor(channel, 10**300)
        raw, = self.link.write(self.link.frame("status"))
        self.assertLessEqual(len(raw), self.link.MAX_FRAME)
        ack = decode_frame(raw)
        self.assertTrue(ack["status"]["sensors_valid"])
        self.assertIn("THRUSTER_OVERCURRENT", self.mcu.faults)

    def test_67_negative_or_non_numeric_readings(self):
        for channel, value, quality, fault in (
            ("battery_v", -1, "OUT_OF_RANGE", "INVALID_BATTERY"),
            ("battery_v", True, "INVALID_TYPE", "INVALID_BATTERY"),
            ("conveyor_a", -0.1, "OUT_OF_RANGE", "INVALID_CURRENT"),
            ("right_thruster_a", "0.0", "INVALID_TYPE", "INVALID_CURRENT"),
        ):
            with self.subTest(channel=channel,value=value):
                self.setUp()
                arm(self.link)
                self.mcu.set_sensor(channel, value)
                ack = self.send("status")
                self.assert_quality(ack, channel, quality)
                self.assert_fault(fault)

    def test_68_invalid_critical_prevents_arm(self):
        self.mcu.s.driver_fault = None
        self.assertTrue(self.send("heartbeat")["accepted"])
        self.assertEqual(self.send("arm")["reason"], "FAULT_LATCHED")
        self.assert_fault("INVALID_DRIVER_FAULT")


    def test_69_future_timestamp_does_not_self_heal(self):
        arm(self.link)
        self.mcu.set_sensor("estop", False, timestamp_ms=20)
        self.assert_quality(self.send("status"), "estop", "INVALID_TIMESTAMP")
        self.clock.advance(20)
        self.assert_quality(self.send("status"), "estop", "INVALID_TIMESTAMP")
        self.assertEqual(self.send("reset")["reason"], "FAULT_STILL_PRESENT")
        self.mcu.set_sensor("estop", False)
        self.assertTrue(self.send("reset")["accepted"])
        self.assertFalse(self.mcu.armed)
        self.safe()


    def test_70_declared_invalid_bin_does_not_enable_conveyor(self):
        self.open_ready()
        self.motor()
        self.mcu.set_sensor("bin_full", False, valid=False)
        ack = self.send("conveyor", {"speed":0.6}, "autonomous")
        self.assertEqual(ack["reason"], "BIN_SENSOR_INVALID")
        self.assert_quality(ack, "bin_full", "DECLARED_INVALID")
        self.assertTrue(self.mcu.armed)
        self.assertEqual(self.mcu.o.left, 0.5)
        self.assertEqual(self.mcu.o.conveyor, 0)
        self.mcu.set_sensor("bin_full", False, valid=True)
        self.mcu.tick()
        self.assertEqual(self.mcu.o.conveyor, 0)


def _reject_non_json_constant(value):
    raise ValueError("Invalid JSON constant: " + value)


def run_tests(stream=None):
    suite = unittest.TestSuite(
        unittest.defaultTestLoader.loadTestsFromTestCase(cls)
        for cls in (TestP5, TestP5EdgeCases))
    result = unittest.TextTestRunner(verbosity=2, stream=stream).run(suite)
    print(f"RESULT: {result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun} passing "
          f"({len(result.failures)} failures, {len(result.errors)} errors)", file=stream)
    assert result.wasSuccessful(), "P5 tests failed"
    return result


if __name__ == '__main__':
    run_tests()
