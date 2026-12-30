"""The 20 cases required by the P6 brief, in the same order, then extra safety cases."""
import unittest

from tests.helpers import armed, collecting, names, neutral, reach
from interfaces import State as S
from mission_manager import ALLOWED, InvalidTransition
from simulation import Simulation


class RequiredCases(unittest.TestCase):
    def test_01_safe_startup(self):
        sim = Simulation()
        sim.run(3000)
        self.assertIs(sim.mission.state, S.IDLE)
        self.assertTrue(neutral(sim))

    def test_02_preflight_failure(self):
        for fault, value in (("battery", 12.5), ("bin_full", True), ("gps_loss", True),
                             ("vision_silence", True), ("obstacle", True), ("nav_silence", True)):
            with self.subTest(fault):
                sim = Simulation()
                sim.inject(fault, value)
                sim.run(1000)
                sim.operator("start")
                sim.run(300)
                sim.operator("arm")
                sim.run(200)
                self.assertFalse(sim.mcu.armed)
                sim.run(6000)
                self.assertIs(sim.mission.state, S.IDLE)
                self.assertIn("PREFLIGHT_FAILED", names(sim))

    def test_03_explicit_arming(self):
        sim = Simulation()
        sim.operator("arm")
        sim.run(100)
        self.assertIs(sim.mission.state, S.IDLE)
        sim.operator("start")
        sim.run(10000)
        self.assertIs(sim.mission.state, S.PREFLIGHT)
        self.assertFalse(sim.mcu.armed)
        sim.operator("arm")
        sim.run(100)
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertTrue(sim.mcu.armed)

    def test_04_search_to_approach(self):
        sim = reach(armed(items=1), S.APPROACH, 3000)
        self.assertEqual(sim.mission.nav_request.kind, "APPROACH")
        self.assertIn("TARGET_CONFIRMED", names(sim))

    def test_05_target_persistence(self):
        sim = armed(items=1)
        sim.inject("flicker", True)       # one missing frame in every three
        sim.run(4000)
        self.assertIs(sim.mission.state, S.SEARCH)
        sim.inject("flicker", False)
        reach(sim, S.APPROACH, 3000)
        event = sim.log.of_type("TARGET_CONFIRMED")[0]
        self.assertEqual(event["data"]["consecutive_frames"], sim.cfg.persistence_frames)

    def test_06_target_loss_during_approach(self):
        sim = reach(armed(items=1), S.APPROACH)
        sim.inject("target_loss", True)
        sim.run(sim.cfg.target_loss_ms + 200)
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertEqual(sim.mission.nav_request.kind, "SEARCH")
        self.assertIn("TARGET_LOST", names(sim))

    def test_07_stale_or_invalid_vision(self):
        for name, value, reason in (("vision_latency", 500, "STALE"), ("confidence", 0.4, "LOW_CONFIDENCE"),
                                    ("confidence", float("nan"), "BAD_CONFIDENCE")):
            with self.subTest(reason):
                sim = armed()
                sim.inject(name, value)
                sim.inject("waste")
                sim.run(3000)
                self.assertNotIn("APPROACH", [e["data"]["target"] for e in sim.log.transitions])
                self.assertIn(reason, [e["detail"] for e in sim.log.of_type("VISION_REJECTED")])

    def test_08_wing_lock_before_conveyor(self):
        sim = reach(armed(items=1), S.COLLECT)
        saw_unlocked = False
        while sim.mission.phase != "COLLECTING":
            if not sim.mcu.wings_ready():
                saw_unlocked = True
                self.assertEqual(sim.mcu.o.conveyor, 0)
            sim.step()
            self.assertIs(sim.mission.state, S.COLLECT)
        self.assertTrue(saw_unlocked)
        order = names(sim)
        self.assertLess(order.index("WINGS_LOCK_CONFIRMED"), order.index("CONVEYOR_CONFIRMED"))

    def test_09_collection_confirmation(self):
        sim = collecting(auto=False)
        sim.run(1000)
        self.assertEqual(sim.mission.collected, 0)     # running the conveyor is not a collection
        sim.inject("collection")
        sim.run(100)
        self.assertEqual(sim.mission.collected, 1)
        reach(sim, S.SEARCH, 2000)
        self.assertEqual(sim.mcu.o.conveyor, 0)

    def test_10_full_bin_and_return(self):
        sim = collecting()
        sim.inject("bin_full", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.RETURN)
        self.assertEqual(sim.mcu.o.conveyor, 0)
        reach(sim, S.IDLE, 60000)
        self.assertTrue(neutral(sim))

    def test_11_low_battery(self):
        sim = armed()
        sim.inject("battery", 12.3)
        sim.run(500)
        self.assertIs(sim.mission.state, S.SEARCH)     # a short dip is ignored
        sim.run(1000)
        self.assertIs(sim.mission.state, S.RETURN)
        sim.inject("battery", 11.8)
        sim.run(100)
        self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_12_localization_failure_rejects_return(self):
        sim = armed()
        sim.inject("gps_loss", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertIn("RETURN_REJECTED", names(sim))
        self.assertTrue(neutral(sim))

    def test_13_communication_loss(self):
        sim = armed()
        sim.run(1000)
        sim.inject("comm_loss", True)
        sim.run(sim.cfg.telemetry_max_age_ms + 100)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertEqual(sim.mission.stop_reason, "COMM_LOSS")
        self.assertEqual(sim.mcu.o.left, 0)            # P5 command lease expired by itself
        sim.run(1000)
        self.assertIn("WATCHDOG", sim.mcu.faults)      # P5 watchdog acted independently
        sim.inject("comm_loss", False)
        sim.run(3000)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertFalse(sim.mcu.armed)

    def test_14_conveyor_jam_and_wing_fault(self):
        sim = collecting()
        sim.inject("jam", True)
        reach(sim, S.FAULT, 3000)
        self.assertIn("CONVEYOR_JAM_LOCKOUT", sim.mission.stop_reason)
        self.assertIn("RECOVERY", [e["detail"] for e in sim.log.of_type("CONVEYOR_STATE")])
        for fault, expected in (("wing_stuck", "WING_MOTION_TIMEOUT"), ("lock_failure", "WING_LOCK_TIMEOUT")):
            with self.subTest(fault):
                sim = armed(items=1)
                sim.inject(fault, True)
                reach(sim, S.FAULT)
                self.assertIn(expected, sim.mission.stop_reason)
                self.assertEqual(sim.log.of_type("CONVEYOR_CONFIRMED"), [])

    def test_15_emergency_stop(self):
        sim = collecting()
        sim.inject("estop", True)
        sim.step()
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertTrue(neutral(sim))
        sim.inject("estop", False)
        sim.run(5000)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertTrue(neutral(sim))

    def test_16_manual_override(self):
        sim = collecting()
        sim.operator("manual")
        sim.run(100)
        self.assertIs(sim.mission.state, S.MANUAL)
        self.assertEqual((sim.mcu.mode, sim.mcu.o.conveyor, sim.mcu.o.left), ("manual", 0, 0))
        sim.operator("manual_drive", left=0.9, right=0.3)
        sim.run(100)
        self.assertEqual((sim.mcu.o.left, sim.mcu.o.right), (0.65, 0.3))   # P5 limit still applies
        sim.run(sim.cfg.manual_drive_hold_ms + 100)
        self.assertEqual(sim.mcu.o.left, 0)
        sim.run(5000)
        self.assertIs(sim.mission.state, S.MANUAL)     # autonomy never resumes by itself
        sim.operator("resume_auto")
        sim.run(100)
        self.assertIs(sim.mission.state, S.SEARCH)

    def test_17_invalid_or_stale_telemetry(self):
        def bad_battery(s):
            return {**s, "sensors": {**s["sensors"], "battery_v": "12.6"}}
        for label, corrupt in (("bad type", bad_battery), ("marked invalid", lambda s: {**s, "valid": False}),
                               ("missing field", lambda s: {k: v for k, v in s.items() if k != "outputs"}),
                               ("future", lambda s: {**s, "timestamp_ms": s["timestamp_ms"] + 999}),
                               ("stale", lambda s: {**s, "timestamp_ms": max(0, s["timestamp_ms"] - 700)})):
            with self.subTest(label):
                sim = armed()
                sim.run(1000)
                sim.p5.corrupt = corrupt
                sim.run(100)
                self.assertIs(sim.mission.state, S.FAULT)
                self.assertFalse(sim.mcu.armed)

    def test_18_operator_abort(self):
        sim = collecting()
        sim.operator("abort")
        sim.run(100)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertEqual(sim.mission.stop_reason, "OPERATOR_ABORT")
        self.assertTrue(neutral(sim))

    def test_19_reset_and_explicit_rearm(self):
        sim = armed()
        sim.inject("estop", True)
        sim.run(100)
        sim.operator("reset")
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        sim.inject("estop", False)
        sim.operator("reset")
        sim.run(3000)
        self.assertIs(sim.mission.state, S.IDLE)
        self.assertFalse(sim.mcu.armed)
        sim.operator("arm")                             # cannot skip preflight
        sim.run(100)
        self.assertFalse(sim.mcu.armed)
        sim.operator("start")
        sim.run(300)
        sim.operator("arm")
        sim.run(100)
        self.assertIs(sim.mission.state, S.SEARCH)

    def test_20_invalid_transitions(self):
        for source in S:
            for target in S:
                if target in ALLOWED[source]:
                    continue
                sim = Simulation()
                sim.mission.state = source
                with self.assertRaises(InvalidTransition):
                    sim.mission._go(target, "test")
                self.assertIs(sim.mission.state, source)
                self.assertIn("TRANSITION_REFUSED", names(sim))


class ExtraSafetyCases(unittest.TestCase):
    def test_leak_stops_and_requests_operator(self):
        sim = armed()
        sim.inject("leak", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertIn("OPERATOR_ASSISTANCE_REQUESTED", names(sim))

    def test_obstacle_holds_then_times_out(self):
        sim = armed()
        sim.run(1000)
        sim.inject("obstacle", True)
        sim.run(200)
        self.assertEqual((sim.mission.state, sim.mcu.o.left), (S.SEARCH, 0))
        sim.inject("obstacle", False)
        sim.run(200)
        self.assertGreater(sim.mcu.o.left, 0)
        sim.inject("obstacle", True)
        sim.run(sim.cfg.obstacle_timeout_ms + 200)
        self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_obstacle_cancels_approach(self):
        sim = reach(armed(items=1), S.APPROACH)
        sim.inject("obstacle", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertEqual(sim.mcu.o.left, 0)

    def test_unconfirmed_collection_is_not_counted_or_repeated(self):
        sim = armed()
        sim.inject("waste", "phantom")
        reach(sim, S.COLLECT)
        reach(sim, S.SEARCH)
        self.assertIn("COLLECTION_UNCONFIRMED", names(sim))
        sim.run(3000)
        self.assertIs(sim.mission.state, S.SEARCH)
        self.assertEqual(sim.mission.collected, 0)

    def test_collection_signal_outside_collect_is_ignored(self):
        sim = armed()
        sim.inject("collection")
        sim.run(100)
        self.assertEqual(sim.mission.collected, 0)
        self.assertIn("COLLECTION_IGNORED", names(sim))

    def test_one_event_counts_once(self):
        sim = collecting()
        from interfaces import CollectionEvent
        event = CollectionEvent("same", sim.clock.now_ms)
        sim._events += [event, event]
        sim.run(100)
        self.assertEqual(sim.mission.collected, 1)

    def test_second_item_while_clearing_is_counted(self):
        sim = collecting()
        sim.inject("collection")
        sim.run(200)
        self.assertEqual(sim.mission.phase, "CLEARING")
        sim.inject("collection")
        sim.run(100)
        self.assertEqual(sim.mission.collected, 2)

    def test_collection_signal_before_conveyor_runs_is_ignored(self):
        sim = reach(armed(items=1), S.COLLECT)
        sim.mission.tel = None
        sim.inject("collection")
        sim.step()
        self.assertEqual(sim.mission.collected, 0)
        self.assertEqual(sim.log.of_type("COLLECTION_IGNORED")[0]["detail"], "not collecting")

    def test_p5_disarming_by_itself_is_a_fault(self):
        sim = armed()
        sim.p5._link.send("disarm")       # P5 disarms with no latched fault
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertEqual(sim.mission.stop_reason, "UNEXPECTED_DISARM")

    def test_safety_beats_operator_in_same_step(self):
        sim = armed()
        sim.operator("manual")
        sim.inject("estop", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)

    def test_nav_silence_and_propulsion_loss(self):
        for fault in ("nav_silence", "propulsion_loss"):
            with self.subTest(fault):
                sim = armed()
                sim.inject(fault, True)
                sim.run(700)
                self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_gps_loss_while_returning(self):
        sim = armed()
        sim.run(8000)
        sim.operator("return_home")
        sim.run(500)
        self.assertIs(sim.mission.state, S.RETURN)
        sim.inject("gps_loss", True)
        sim.run(100)
        self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_too_little_energy_blocks_return(self):
        sim = armed()
        sim.inject("battery", 11.9)
        sim.run(1200)
        self.assertIs(sim.mission.state, S.SAFE_STOP)
        self.assertIn("INSUFFICIENT_ENERGY", sim.log.of_type("RETURN_REJECTED")[0]["detail"])

    def test_vision_silence_stops_search(self):
        sim = armed()
        sim.inject("vision_silence", True)
        sim.run(sim.cfg.vision_silence_ms + 200)
        self.assertIs(sim.mission.state, S.SAFE_STOP)

    def test_non_finite_p5_sensor(self):
        """P5 reports NaN as an unusable reading and disarms; P6 names the cause."""
        sim = armed()
        sim.inject("battery", float("nan"))
        sim.run(100)
        self.assertIs(sim.mission.state, S.FAULT)
        self.assertIn("INVALID_BATTERY", sim.mission.stop_reason)
        self.assertFalse(sim.mcu.armed)

    def test_several_items(self):
        sim = armed()
        for x, y in ((6, 0.5), (11, -0.5), (14, 3)):
            sim.world.add(x, y)
        self.assertTrue(sim.run_until(lambda s: s.mission.collected == 3, 120000))


if __name__ == "__main__":
    unittest.main()
