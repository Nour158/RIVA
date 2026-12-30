"""Regression tests for the independent P6 code review. Class names follow the review's item numbers."""
import copy
import math
import unittest
from dataclasses import replace

from tests.helpers import armed, collecting, names, neutral, reach
from interfaces import MissionConfig, P5Telemetry, State as S, VisionObservation
from mission_manager import TargetGate
from simulation import Simulation

TARGET = {"valid": True, "track_id": 0, "label": "litter", "confidence": 0.8, "bbox_xywh": (300, 100, 40, 60),
          "horizontal_error": 0.0, "aligned": True, "frame_width": 640, "frame_height": 480, "frame_index": 0}


def states(sim):
    return [e["data"]["target"] for e in sim.log.transitions]


def force_nav(sim, **changes):
    original = sim.nav.status
    sim.nav.status = lambda: replace(original(), **changes)


def approaching():
    sim = reach(armed(items=1), S.APPROACH)
    sim.run(300)
    assert sim.mcu.o.left > 0
    return sim


class Item1_CollectAuthorization(unittest.TestCase):
    BAD = {
        "no target": lambda o: replace(o, valid=False, track_id=None, label=None, confidence=None, bbox_xywh=None,
                                       horizontal_error=None, aligned=False),
        "low confidence": lambda o: replace(o, confidence=0.2),
        "stale": lambda o: replace(o, source_timestamp_ms=o.source_timestamp_ms - 400),
        "malformed": lambda o: replace(o, confidence=float("nan")),
        "wrong class": lambda o: replace(o, label="person"),
        "other track": lambda o: replace(o, track_id=o.track_id + 7),
    }

    def test_bad_frame_never_authorizes_collect_and_holds_motion(self):
        for label, tamper in self.BAD.items():
            with self.subTest(label):
                sim = approaching()
                sim.run_until(lambda s: s.clock.now_ms % 100 == 50, 200)
                sim.vision.tamper = tamper
                force_nav(sim, collection_ready=True)
                sim.step()                                   # the first bad frame arrives now
                self.assertEqual((sim.mcu.o.left, sim.mcu.o.right), (0, 0))
                # A different track may earn its own approach after five new frames, so check that case sooner.
                sim.run(300 if label == "other track" else 1000)
                self.assertNotIn("COLLECT", states(sim))

    def test_good_frame_does_authorize_collect(self):
        sim = approaching()
        force_nav(sim, collection_ready=True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.COLLECT)

    def test_motion_resumes_after_one_bad_frame(self):
        sim = approaching()
        sim.vision.tamper = self.BAD["low confidence"]
        sim.run(100)
        self.assertEqual(sim.mcu.o.left, 0)
        sim.vision.tamper = None
        sim.run(200)
        self.assertIs(sim.mission.state, S.APPROACH)
        self.assertGreater(sim.mcu.o.left, 0)

    def test_silent_camera_holds_motion_before_the_loss_timeout(self):
        sim = approaching()
        sim.inject("vision_silence", True)
        sim.run(sim.cfg.vision_max_age_ms + 100)
        self.assertIs(sim.mission.state, S.APPROACH)
        self.assertEqual(sim.mcu.o.left, 0)

    def test_blind_creep_during_collect_is_bounded(self):
        sim = collecting(auto=False)
        self.assertGreater(sim.mcu.o.left, 0)
        sim.inject("target_loss", True)
        sim.run(sim.cfg.collect_blind_creep_ms + 300)
        self.assertIs(sim.mission.state, S.COLLECT)
        self.assertEqual(sim.mcu.o.left, 0)


class Item2_VisionValidation(unittest.TestCase):
    def setUp(self):
        self.gate = TargetGate(MissionConfig.load())
        self.obs = VisionObservation.from_p4(TARGET, 1000, True)

    def test_field_rejections(self):
        cases = [({"label": "person"}, "LABEL_NOT_ALLOWED"), ({"label": None}, "BAD_LABEL"), ({"label": 3}, "BAD_LABEL"),
                 ({"track_id": -1}, "BAD_TRACK_ID"), ({"track_id": True}, "BAD_TRACK_ID"),
                 ({"bbox_xywh": (620, 100, 40, 60), "horizontal_error": 1.0}, "BBOX_OUT_OF_FRAME"),
                 ({"bbox_xywh": (300, -20, 40, 60)}, "BBOX_OUT_OF_FRAME"),
                 ({"bbox_xywh": (300, 450, 40, 60)}, "BBOX_OUT_OF_FRAME"),
                 ({"bbox_xywh": (10 ** 400, 1, 1, 1)}, "BAD_BBOX"),
                 ({"aligned": "yes"}, "BAD_ALIGNED_FLAG"), ({"source_timestamp_ms": -5}, "NO_TIMESTAMP")]
        for change, reason in cases:
            with self.subTest(change=change):
                self.assertEqual(self.gate.offer(replace(self.obs, **change), 1000), reason)

    def test_andrews_labels_are_accepted_in_any_case(self):
        for label in ("bottle", "Bottle", "litter", "mock_bottle", "mock_litter"):
            with self.subTest(label):
                self.assertIsNone(TargetGate(MissionConfig.load()).offer(replace(self.obs, label=label), 1000))

    def test_repeated_capture_time_never_persists(self):
        reasons = [self.gate.offer(replace(self.obs, frame_index=i), 1000) for i in range(20)]
        self.assertEqual(set(reasons[1:]), {"TIMESTAMP_NOT_INCREASING"})
        self.assertIsNone(self.gate.persistent_target(1000))

    def test_time_running_backwards_is_rejected(self):
        self.gate.offer(replace(self.obs, frame_index=5), 1000)
        late = replace(self.obs, frame_index=6, source_timestamp_ms=950)
        self.assertEqual(self.gate.offer(late, 1000), "TIMESTAMP_NOT_INCREASING")

    def test_rejected_frame_breaks_persistence(self):
        for i in range(4):
            self.gate.offer(replace(self.obs, frame_index=i, source_timestamp_ms=1000 + i * 50), 1200)
        self.gate.offer(replace(self.obs, frame_index=4, source_timestamp_ms=1200, label="person"), 1200)
        self.gate.offer(replace(self.obs, frame_index=5, source_timestamp_ms=1250), 1250)
        self.assertIsNone(self.gate.persistent_target(1250))

    def test_exact_duplicate_is_ignored_without_losing_the_target(self):
        for i in range(5):
            frame = replace(self.obs, frame_index=i, source_timestamp_ms=1000 + i * 50)
            self.gate.offer(frame, 1200)
            self.assertEqual(self.gate.offer(frame, 1200), "OLD_OR_DUPLICATE_FRAME")
        self.assertEqual(self.gate.count, 5)
        self.assertIsNotNone(self.gate.persistent_target(1200))

    def test_camera_restart_starts_persistence_again(self):
        for i in range(100, 105):
            self.gate.offer(replace(self.obs, frame_index=i, source_timestamp_ms=i * 50), i * 50)
        self.assertIsNotNone(self.gate.persistent_target(5200))
        reasons = [self.gate.offer(replace(self.obs, frame_index=i, source_timestamp_ms=5300 + i * 50), 5300 + i * 50)
                   for i in range(5)]
        self.assertEqual(reasons, ["CAMERA_RESTART"] + [None] * 4)
        self.assertIsNone(self.gate.persistent_target(5500))      # four good frames since the restart

    def test_camera_restart_cancels_approach_then_recovers(self):
        sim = approaching()
        sim.inject("camera_restart")
        sim.run(200)
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertIn("CAMERA_RESTART", names(sim))
        reach(sim, S.APPROACH, 3000)                              # vision is usable again, not locked out

    def test_restart_and_new_target_in_one_step_is_not_the_old_target(self):
        """The new camera session reuses track 0 for something else before P6 has reacted."""
        sim = approaching()
        good = sim.vision.latest
        now = sim.clock.now_ms + 50
        force_nav(sim, collection_ready=True)
        sim.vision.poll = lambda: [replace(good, frame_index=i, source_timestamp_ms=now - 10 + i) for i in range(2)]
        sim.step()
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertNotIn("COLLECT", states(sim))


def delayed(ms):
    return lambda s: {**s, "timestamp_ms": max(0, s["timestamp_ms"] - ms)}


class Item3_Telemetry(unittest.TestCase):
    def test_unsafe_link_flags_while_armed(self):
        for field in ("connected", "heartbeat_ok"):
            with self.subTest(field):
                sim = armed()
                sim.p5.corrupt = lambda s: {**s, field: False}
                sim.step()
                self.assertIs(sim.mission.state, S.FAULT)
                self.assertFalse(sim.mcu.armed)

    def test_active_safety_sensor_without_a_latched_fault(self):
        for flag in ("estop", "leak", "driver_fault"):
            with self.subTest(flag):
                sim = armed()
                sim.p5.corrupt = lambda s: {**s, "sensors": {**s["sensors"], flag: True}}
                sim.step()
                self.assertIs(sim.mission.state, S.FAULT)
                self.assertFalse(sim.mcu.armed)

    def test_every_field_is_required_and_typed(self):
        good = Simulation().p5._link.send("status")["status"]
        P5Telemetry.parse(good)
        def leaves(node, path=()):
            for key, value in node.items():
                yield path + (key,)
                if isinstance(value, dict):
                    yield from leaves(value, path + (key,))
        for path in leaves(good):
            for label, bad in (("missing", KeyError), ("text", "?"), ("none", None), ("nan", float("nan")),
                               ("list", [1]), ("huge", 10 ** 400)):
                broken = copy.deepcopy(good)
                node = broken
                for key in path[:-1]:
                    node = node[key]
                if bad is KeyError:
                    del node[path[-1]]
                elif isinstance(node[path[-1]], str) and label == "text" and path[-1] in ("session", "source", "quality"):
                    continue                                       # any text is a legal identifier
                elif path == ("conveyor_interlock",) and label in ("text", "none"):
                    continue                                       # both are legal here
                else:
                    node[path[-1]] = bad
                with self.subTest(field=".".join(path), change=label), self.assertRaises(ValueError):
                    P5Telemetry.parse(broken)

    def test_sensor_value_and_quality_must_agree(self):
        good = Simulation().p5._link.send("status")["status"]
        q = good["sensor_quality"]["bin_full"]
        for label, change in (
                ("null but valid", {"sensors": {**good["sensors"], "bin_full": None}}),
                ("value but invalid", {"sensor_quality": {**good["sensor_quality"], "bin_full": {**q, "valid": False, "quality": "STALE"}}, "sensors_valid": False}),
                ("flag contradicts", {"sensor_quality": {**good["sensor_quality"], "bin_full": {**q, "quality": "STALE"}}}),
                ("unknown quality", {"sensor_quality": {**good["sensor_quality"], "bin_full": {**q, "valid": False, "quality": "FINE"}}}),
                ("summary contradicts", {"sensors_valid": False}),
                ("full bin without interlock", {"sensors": {**good["sensors"], "bin_full": True}, "conveyor_interlock": None})):
            with self.subTest(label), self.assertRaises(ValueError):
                P5Telemetry.parse({**good, **change})

    def test_out_of_range_values(self):
        good = Simulation().p5._link.send("status")["status"]
        for group, key, value in (("outputs", "left", 1.5), ("outputs", "conveyor", -2), ("outputs", "left_wing", 2),
                                  ("outputs", "right_lock", "MAYBE"), ("sensors", "battery_v", -1),
                                  ("sensors", "conveyor_a", -0.1)):
            with self.subTest(key), self.assertRaises(ValueError):
                P5Telemetry.parse({**good, group: {**good[group], key: value}})
        for faults in (["ESTOP", 5], [""], ["LEAK", "LEAK"], "ESTOP"):
            with self.subTest(faults=faults), self.assertRaises(ValueError):
                P5Telemetry.parse({**good, "faults": faults})

    def test_unknown_fault_code_still_stops(self):
        sim = armed()
        sim.p5.corrupt = lambda s: {**s, "faults": ["NEW_P5_FAULT"]}
        sim.step()
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertIn("NEW_P5_FAULT (unrecognised)", sim.mission.stop_reason)

    def test_malformed_replies_fail_closed(self):
        for label, change in (("not a dict", lambda r: "ok"), ("no status", lambda r: {k: v for k, v in r.items() if k != "status"}),
                              ("accepted text", lambda r: {**r, "accepted": "yes"}), ("no reason", lambda r: {**r, "reason": None}),
                              ("contradiction", lambda r: {**r, "accepted": True, "reason": "NOT_ARMED"}),
                              ("wrong sequence", lambda r: {**r, "seq": 0}), ("wrong session", lambda r: {**r, "session": "x"}),
                              ("not an ack", lambda r: {**r, "kind": "hello"})):
            with self.subTest(label):
                sim = armed()
                sim.p5.corrupt_reply = change
                sim.step()
                self.assertIs(sim.mission.state, S.FAULT)
                self.assertFalse(sim.mcu.armed)

    def test_disarmed_p5_with_active_output_is_a_fault(self):
        sim = Simulation()
        sim.run(200)
        sim.p5.corrupt = lambda s: {**s, "outputs": {**s["outputs"], "conveyor": 0.5}}
        sim.step()
        self.assertIs(sim.mission.state, S.FAULT)


class Item4_CommandResponses(unittest.TestCase):
    @staticmethod
    def record(sim):
        sent, original = [], sim.p5.send

        def send(kind, data=None, source="system"):
            sent.append((kind, data, sim.mission.state))
            return original(kind, data, source)
        sim.p5.send = send
        return sent

    def test_fault_in_a_command_response_stops_before_the_next_command(self):
        for trigger in ("propulsion", "conveyor"):
            with self.subTest(trigger):
                sim = collecting()
                original, after = sim.p5.send, []
                sim.mission._conveyor_sent_ms = -10_000            # so a conveyor renewal follows propulsion

                def send(kind, data=None, source="system"):
                    if sim.mcu.s.leak:
                        after.append((kind, data))
                    if kind == trigger:
                        sim.mcu.s.leak = True                      # the leak starts while this command is handled
                    return original(kind, data, source)
                sim.p5.send = send
                sim.run_until(lambda s: s.mcu.s.leak, 1000)
                self.assertIs(sim.mission.state, S.FAULT)          # in the same step, not the next one
                self.assertEqual({k for k, _ in after} - {"disarm", "status", "heartbeat"}, set())

    def test_lost_arm_acknowledgement_does_not_leave_p5_armed(self):
        sim = Simulation()
        sim.run(300)
        sim.operator("start")
        sim.run(300)
        original = sim.p5.send

        def send(kind, data=None, source="system"):
            sim.p5.reply_lost = kind == "arm"
            ack = original(kind, data, source)
            sim.p5.reply_lost = False
            return ack
        sim.p5.send = send
        sim.operator("arm")
        sim.run(100)
        self.assertNotIn("SEARCH", states(sim))
        self.assertFalse(sim.mcu.armed)

    def test_arm_with_all_replies_lost_is_still_cancelled(self):
        sim = Simulation()
        sim.run(300)
        sim.operator("start")
        sim.run(300)
        original = sim.p5.send

        def send(kind, data=None, source="system"):
            sim.p5.reply_lost = sim.p5.reply_lost or kind == "arm"
            return original(kind, data, source)
        sim.p5.send = send
        sim.operator("arm")
        sim.run(100)
        self.assertFalse(sim.mcu.armed)

    def test_delayed_telemetry_does_not_confirm_a_newer_command(self):
        sim = reach(armed(items=1), S.COLLECT)
        sim.run_until(lambda s: s.mission.phase == "CONFIRMING_CONVEYOR", 5000)
        sim.p5.corrupt = delayed(400)
        sim.run(300)
        self.assertEqual(sim.mission.phase, "CONFIRMING_CONVEYOR")
        sim.run(200)
        self.assertEqual(sim.mission.phase, "COLLECTING")

    def test_collection_does_not_finish_without_replies(self):
        sim = collecting()
        sim.inject("collection")
        sim.run(300)
        self.assertEqual(sim.mission.phase, "CLEARING")
        sim.inject("reply_loss", True)
        sim.run(1000)
        self.assertNotIn("SEARCH", states(sim)[states(sim).index("COLLECT"):])
        self.assertIs(sim.mission.state, S.FAULT)

    def test_command_response_alone_does_not_confirm_the_conveyor(self):
        sim = reach(armed(items=1), S.COLLECT)
        sim.run_until(lambda s: s.mission.phase == "CONFIRMING_CONVEYOR", 5000)
        sim.inject("comm_loss", True)                              # only the command's own reply was ever received
        sim.run(300)
        self.assertNotIn("CONVEYOR_CONFIRMED", names(sim))

    def test_no_motion_is_requested_without_a_reply(self):
        sim = armed()
        sim.run(1000)
        self.assertGreater(sim.mcu.o.left, 0)
        sim.inject("reply_loss", True)                             # P5 still hears P6
        sim.step()
        self.assertEqual((sim.mcu.o.left, sim.mcu.o.right), (0, 0))
        sim.run(700)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertFalse(sim.mcu.armed)

    def test_item_is_not_counted_on_old_telemetry(self):
        sim = collecting()
        sim.inject("comm_loss", True)
        sim.inject("collection")
        sim.run(100)
        self.assertEqual(sim.mission.collected, 0)

    def test_item_waits_for_the_next_good_reply(self):
        sim = collecting()
        sim.inject("reply_loss", True)
        sim.inject("collection")
        sim.step()
        self.assertEqual(sim.mission.collected, 0)
        sim.inject("reply_loss", False)
        sim.step()
        self.assertEqual(sim.mission.collected, 1)

    def test_unconfirmed_conveyor_stop_ends_in_safe_stop(self):
        sim = collecting()
        original = sim.p5.send
        sim.p5.send = lambda kind, data=None, source="system": (
            original("status") if kind == "conveyor" and data == {"speed": 0} else original(kind, data, source))
        sim.p5.corrupt = lambda s: {**s, "outputs": {**s["outputs"], "conveyor": 0.6}} if s["armed"] else s
        sim.inject("collection")
        sim.run(sim.cfg.conveyor_clear_ms + sim.cfg.stop_confirm_ms + 300)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertIn("CONVEYOR_STOP_NOT_CONFIRMED", sim.mission.stop_reason)


class Item5_ReturnAndSafeStop(unittest.TestCase):
    def test_minimum_voltage_applies_during_return(self):
        sim = armed()
        sim.run(8000)
        sim.operator("return_home")
        sim.run(300)
        self.assertIs(sim.mission.state, S.RETURN)
        sim.inject("battery", 12.0)
        sim.run(100)
        self.assertIs(sim.mission.state, S.RETURN)                 # exactly the minimum is allowed
        sim.inject("battery", 11.95)                               # above the 11.8 V stop level
        sim.run(100)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertIn("INSUFFICIENT_ENERGY", sim.mission.stop_reason)

    def test_unconfirmed_safe_stop_becomes_fault(self):
        for loss in ("comm_loss", "reply_loss"):
            with self.subTest(loss):
                sim = armed()
                sim.run(500)
                sim.inject(loss, True)
                sim.operator("abort")
                sim.step()
                self.assertIs(sim.mission.state, S.SAFE_STOP)
                sim.run(sim.cfg.stop_confirm_ms + 100)
                self.assertIs(sim.mission.state, S.FAULT)
                self.assertIn("STOP_NOT_CONFIRMED", sim.mission.stop_reason)
                self.assertNotIn("NEUTRAL_CONFIRMED", names(sim))
                sim.run(1500)
                self.assertFalse(sim.mcu.armed)

    def test_delayed_telemetry_does_not_confirm_the_stop(self):
        sim = armed()
        sim.mission.p5.corrupt = lambda s: {**delayed(400)(s), "armed": True} if sim.mission.state is S.SEARCH else delayed(400)(s)
        sim.run(100)
        sim.operator("abort")
        sim.run(300)
        self.assertNotIn("NEUTRAL_CONFIRMED", names(sim))
        sim.run(150)
        self.assertIn("NEUTRAL_CONFIRMED", names(sim))
        self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_invalid_telemetry_also_escalates(self):
        sim = armed()
        original = sim.p5.send

        def send(kind, data=None, source="system"):
            if kind == "disarm":
                sim.p5.corrupt = lambda s: {**s, "valid": False}
            return original(kind, data, source)
        sim.p5.send = send
        sim.operator("abort")
        sim.run(sim.cfg.stop_confirm_ms + 150)
        self.assertIs(sim.mission.state, S.FAULT)

    def test_confirmed_safe_stop_stays_safe_stop(self):
        sim = armed()
        sim.operator("abort")
        sim.run(3000)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertEqual(names(sim).count("NEUTRAL_CONFIRMED"), 1)

    def test_recovery_after_comm_loss_still_needs_reset_and_arm(self):
        sim = armed()
        sim.inject("comm_loss", True)
        sim.operator("abort")
        sim.run(2000)
        sim.operator("reset")
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        sim.inject("comm_loss", False)
        sim.run(2000)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertTrue(neutral(sim))
        sim.operator("reset")
        sim.run(100)
        self.assertIs(sim.mission.state, S.IDLE)
        self.assertFalse(sim.mcu.armed)


class Item6_ObstacleDuringCollect(unittest.TestCase):
    def test_before_the_item_is_confirmed_collection_is_cancelled(self):
        for phase in ("CONFIRMING_WINGS", "CONFIRMING_CONVEYOR", "COLLECTING"):
            with self.subTest(phase):
                sim = reach(armed(items=1), S.COLLECT)
                sim.inject("auto_intake", False)
                self.assertTrue(sim.run_until(lambda s: s.mission.phase == phase, 5000))
                if phase == "CONFIRMING_WINGS":
                    sim.run(300)
                    self.assertNotEqual(sim.mcu.o.left_wing, 0)
                sim.inject("obstacle", True)
                sim.run(100)
                o = sim.mcu.o
                self.assertIs(sim.mission.state, S.SEARCH)
                self.assertEqual((o.left, o.right, o.conveyor, o.left_wing, o.right_wing), (0,) * 5)
                position = list(sim.hardware.position)
                sim.run(1000)
                self.assertEqual(sim.hardware.position, position)  # wings do not move near the obstacle
                sim.inject("obstacle", False)
                sim.run(200)                                        # it may now approach the same item again
                self.assertEqual(sim.mission.collected, 0)

    def test_confirmed_item_finishes_clearing_without_motion(self):
        sim = collecting()
        sim.inject("collection")
        sim.run(100)
        sim.inject("obstacle", True)
        sim.run(200)
        self.assertEqual((sim.mission.state, sim.mission.phase, sim.mcu.o.left), (S.COLLECT, "CLEARING", 0))
        sim.run(600)
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertEqual((sim.mission.collected, sim.mcu.o.conveyor), (1, 0))

    def test_obstacle_that_stays_ends_in_safe_stop(self):
        sim = collecting()
        sim.inject("obstacle", True)
        sim.run(sim.cfg.obstacle_timeout_ms + 300)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertEqual(sim.mission.stop_reason, "OBSTACLE_TIMEOUT")

    def test_wings_close_after_the_obstacle_clears(self):
        sim = collecting()
        sim.world.items.clear()
        sim.inject("obstacle", True)
        sim.run(500)
        sim.inject("obstacle", False)
        sim.run(3000)
        self.assertEqual(sim.mcu.wing_state, "CLOSED")


class UpdatedP5(unittest.TestCase):
    """Behaviour added by Jaslim's update of 25 December 2026."""
    CRITICAL = ("estop", "leak", "driver_fault", "battery_v", "conveyor_a", "left_thruster_a", "right_wing.locked")

    def test_unusable_critical_sensor_stops_with_its_name(self):
        for channel in self.CRITICAL:
            with self.subTest(channel):
                sim = armed()
                sim.inject("sensor_invalid", channel)
                sim.step()
                self.assertIs(sim.mission.state, S.FAULT)
                self.assertIn("P5 fault: INVALID_", sim.mission.stop_reason)
                self.assertNotIn("unrecognised", sim.mission.stop_reason)
                self.assertTrue(neutral(sim))

    def test_unknown_battery_forbids_return(self):
        sim = armed()
        sim.inject("battery_sensor_fault", True)
        sim.run(100)
        self.assertIsNone(sim.mission.tel.battery_v)
        self.assertIn("INSUFFICIENT_ENERGY", sim.mission.return_blockers())

    def test_p6_stops_even_if_p5_did_not_latch_the_fault(self):
        sim = armed()
        sim.inject("sensor_invalid", "leak")
        sim.p5.corrupt = lambda s: {**s, "faults": [], "armed": True}
        sim.step()
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertIn("leak DECLARED_INVALID", sim.mission.stop_reason)

    def test_frozen_sensor_is_caught_by_age(self):
        sim = armed()
        sim.inject("sensor_frozen", "battery_v")
        sim.run(200)
        self.assertIs(sim.mission.state, S.SEARCH)
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertIn("STALE_CRITICAL_SENSOR", sim.mission.stop_reason)

    def test_recovery_needs_the_sensor_a_reset_and_a_new_arm(self):
        sim = armed()
        sim.inject("sensor_invalid", "estop")
        sim.run(100)
        sim.operator("reset")
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        sim.inject("sensor_ok", "estop")
        sim.run(2000)
        self.assertIs(sim.mission.state, S.FAULT)
        sim.operator("reset")
        sim.run(100)
        self.assertIs(sim.mission.state, S.IDLE)
        self.assertFalse(sim.mcu.armed)

    def test_bin_sensor_failure_ends_collection_and_returns(self):
        sim = collecting()
        sim.inject("bin_sensor_fault", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.RETURN)
        self.assertEqual((sim.mcu.o.conveyor, sim.mission.collected), (0, 0))
        self.assertTrue(sim.mcu.armed)                             # P5 treats it as a conveyor-only interlock
        reach(sim, S.IDLE, 60000)

    def test_bin_sensor_failure_with_return_blocked_stops(self):
        sim = armed()
        sim.inject("battery", 11.95)
        sim.inject("bin_sensor_fault", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_preflight_fails_without_bin_or_battery_reading(self):
        for fault, check in (("bin_sensor_fault", "Bin not full"), ("battery_sensor_fault", "Battery")):
            with self.subTest(fault):
                sim = Simulation()
                sim.inject(fault, True)
                sim.operator("start")
                sim.run(200)
                if sim.mission.state is S.PREFLIGHT:
                    self.assertFalse(sim.mission.preflight_report[check][0])
                sim.operator("arm")
                sim.run(100)
                self.assertFalse(sim.mcu.armed)


class Item10_Labels(unittest.TestCase):
    def test_every_export_says_simulation(self):
        import tempfile
        from pathlib import Path
        sim = armed()
        with tempfile.TemporaryDirectory() as folder:
            sim.log.export(folder)
            for path in Path(folder).iterdir():
                with self.subTest(path.name):
                    rows = path.read_text(encoding="utf-8").splitlines()
                    if path.suffix == ".csv":
                        self.assertTrue(all("SIMULATION" in r for r in rows[1:]))
                    else:
                        self.assertIn('"mode": "SIMULATION"', path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
