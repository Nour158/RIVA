import json
import random
import tempfile
import unittest
from pathlib import Path

from tests.helpers import armed
from interfaces import State as S
from mission_manager import ALLOWED, OPERATOR_COMMANDS
from scenarios import SCENARIOS, run_scenario
from simulation import Simulation

TOGGLES = ("target_loss", "bin_full", "gps_loss", "propulsion_loss", "nav_silence", "obstacle", "jam",
           "wing_stuck", "lock_failure", "leak", "estop", "comm_loss", "reply_loss", "vision_silence", "flicker",
           "bin_sensor_fault", "battery_sensor_fault")


DAMAGE = (lambda s: {**s, "connected": False}, lambda s: {**s, "heartbeat_ok": False}, lambda s: None,
          lambda s: {**s, "faults": "none"}, lambda s: {**s, "outputs": {}},
          lambda s: {**s, "sensors": {**s["sensors"], "battery_v": 10 ** 400}})


class ReplayAndLogs(unittest.TestCase):
    def test_all_scenarios_and_their_replays(self):
        for key in SCENARIOS:
            _, rows = run_scenario(key)
            for text, ok in rows:
                with self.subTest(scenario=key, check=text):
                    self.assertTrue(ok)

    def test_exports(self):
        sim = armed(items=1)
        sim.run(2000)
        with tempfile.TemporaryDirectory() as folder:
            sim.log.export(folder, statistics=sim.mission.statistics())
            data = json.loads((Path(folder) / "event_log.json").read_text())
            self.assertEqual(data["mode"], "SIMULATION")
            self.assertEqual(len(data["events"]), len(sim.log.events))
            self.assertIn("SIMULATION", (Path(folder) / "mission_trace.csv").read_text())


class Stress(unittest.TestCase):
    """Seeded random operator commands and faults: the invariants must hold on every tick."""

    def test_invariants(self):
        visited = set()
        for seed in range(60):
            rng, sim, active = random.Random(seed), Simulation(), set()
            armed_requested = 0
            previous = sim.mission.state
            for tick in range(1200):
                if rng.random() < 0.05:
                    name = rng.choice(OPERATOR_COMMANDS + ("start", "arm", "reset") * 3)
                    armed_requested += name == "arm"
                    args = {"left": rng.uniform(-1, 1), "right": rng.uniform(-1, 1)} if name == "manual_drive" else {}
                    sim.operator(name, **args)
                if rng.random() < 0.02:
                    sim.inject("waste")
                if rng.random() < 0.006:
                    name = rng.choice(TOGGLES)
                    active.add(name)
                    sim.inject(name, True)
                elif active and rng.random() < 0.04:
                    name = rng.choice(sorted(active))
                    active.remove(name)
                    sim.inject(name, False)
                if rng.random() < 0.01:
                    sim.inject("collection")
                if rng.random() < 0.004:
                    sim.inject("camera_restart")
                if rng.random() < 0.01:
                    sim.inject("label", rng.choice(("mock_litter", "mock_litter", "person")))
                if rng.random() < 0.01:
                    sim.inject("confidence", rng.choice((0.86, 0.86, 0.3)))
                if rng.random() < 0.002:
                    sim.inject("battery", rng.choice((13.0, 13.0, 12.3, 11.95, 11.7)))
                sim.p5.corrupt = rng.choice(DAMAGE) if rng.random() < 0.0015 else None
                was_armed = sim.mcu.armed
                sim.step()
                m, o = sim.mission, sim.mcu.o
                where = (seed, tick, m.state)
                if m.state is not previous:
                    visited.add(m.state)
                    previous = m.state
                if sim.mcu.armed and not was_armed:
                    self.assertGreater(armed_requested, 0, where)
                if sim.p5.link_up and m.state in (S.IDLE, S.PREFLIGHT, S.SAFE_STOP, S.FAULT):
                    self.assertFalse(sim.mcu.armed, where)
                    self.assertEqual((o.left, o.right, o.conveyor, o.left_wing, o.right_wing), (0,) * 5, where)
                if sim.p5.link_up and m.state is S.APPROACH and (o.left or o.right):
                    self.assertIsNotNone(m.gate.current_target(sim.clock.now_ms), where)
                    self.assertFalse(sim.nav.obstacle, where)
                if sim.p5.link_up and sim.nav.obstacle and m.state is not S.MANUAL:
                    self.assertEqual((o.left, o.right, o.left_wing, o.right_wing), (0,) * 4, where)
                if sim.p5.link_up and m.state is S.RETURN:
                    self.assertGreaterEqual(sim.mcu.s.battery_v, sim.cfg.battery_min_for_return_v, where)
                if m.state is S.SAFE_STOP and not m._stop_confirmed:
                    self.assertLess(sim.clock.now_ms - m.entered_ms, sim.cfg.stop_confirm_ms, where)
                if o.conveyor and sim.p5.link_up and not sim.p5.reply_lost:
                    self.assertIs(m.state, S.COLLECT, where)
                    self.assertTrue(sim.mcu.wings_ready(), where)
            for e in sim.log.transitions:
                self.assertIn(S(e["data"]["target"]), ALLOWED[S(e["data"]["source"])])
            self.assertEqual(sim.log.of_type("TRANSITION_REFUSED"), [])
        self.assertEqual(visited, set(S))


if __name__ == "__main__":
    unittest.main()
