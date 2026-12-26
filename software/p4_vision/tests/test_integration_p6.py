"""Real P4 pipeline driving Mohanad's unmodified P6 (which contains Jaslim's P5). Simulation only.

Set RIVA_P6_PATH to the unpacked P6-Mission folder; otherwise these tests are skipped.
"""
import json
import os
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from integration import run_p6_replay as runner
from riva_vision.tracker import Detection

P6 = os.environ.get("RIVA_P6_PATH")


class CentredBox:
    """Stands in for the model in video tests: one litter box in the middle of every frame."""

    def detect(self, frame):
        h, w = frame.shape[:2]
        return [Detection((w / 2 - 20, h / 2 - 20, 40, 40), .9, "litter")]


@unittest.skipUnless(P6, "set RIVA_P6_PATH to the unpacked P6-Mission folder")
class PondMission(unittest.TestCase):
    def start(self, items=((4, .6),), **options):
        sim, vision = runner.pond_simulation(P6, **options)
        for distance, side in items:
            sim.world.add_ahead(distance=distance, side=side)
        return sim, vision

    def armed(self, sim):
        self.assertTrue(runner.start_and_arm(sim), sim.mission.preflight_report)

    def reach(self, sim, state, limit_ms=40000):
        self.assertTrue(sim.run_until(lambda s: s.mission.state.value == state, limit_ms),
                        f"never reached {state}; now {sim.mission.state.value}")

    def neutral(self, sim):
        o = sim.mcu.o
        self.assertEqual((o.left, o.right, o.conveyor), (0, 0, 0))

    def events(self, sim, text):
        return [e for e in sim.log.events if text in (e["event"], e["detail"])]

    def test_normal_collection(self):
        sim, _ = self.start()
        self.armed(sim)
        self.assertTrue(sim.run_until(lambda s: s.mission.collected == 1, 40000))

    def test_target_loss_cancels_approach(self):
        sim, _ = self.start()
        self.armed(sim)
        self.reach(sim, "APPROACH")
        sim.inject("target_loss")
        sim.run(400)
        self.neutral(sim)
        self.reach(sim, "SEARCH", 2000)

    def test_stale_frames_block_preflight(self):
        sim, _ = self.start()
        sim.inject("vision_latency", 350)
        self.assertFalse(runner.start_and_arm(sim))
        self.assertFalse(sim.mcu.armed)
        self.assertEqual(sim.mission.gate.last_rejection, "STALE")

    def test_slow_frame_rate_never_approaches(self):
        sim, _ = self.start(period_ms=350)
        self.armed(sim)
        sim.run(8000)
        self.assertNotIn(sim.mission.state.value, ("APPROACH", "COLLECT"))

    def test_repeated_frame_rejected(self):
        sim, vision = self.start()
        sim.run(500)
        self.assertEqual(sim.mission.gate.offer(vision.latest, sim.clock.now_ms), "OLD_OR_DUPLICATE_FRAME")

    def test_p4_restart_detected_with_new_stream_id(self):
        sim, vision = self.start()
        self.armed(sim)
        self.reach(sim, "APPROACH")
        before = vision.stream_id
        sim.inject("camera_restart")
        sim.run(200)
        self.assertNotEqual(vision.stream_id, before)
        self.assertTrue(self.events(sim, "CAMERA_RESTART"))

    def test_silent_vision_stops_the_mission(self):
        sim, _ = self.start(items=())
        self.armed(sim)
        sim.inject("vision_silence")
        self.reach(sim, "SAFE_STOP", 8000)
        self.neutral(sim)

    def test_silent_vision_during_approach_holds_motors(self):
        sim, _ = self.start()
        self.armed(sim)
        self.reach(sim, "APPROACH")
        sim.inject("vision_silence")
        sim.run(500)
        self.neutral(sim)

    def test_emergency_stop(self):
        sim, _ = self.start()
        self.armed(sim)
        self.reach(sim, "COLLECT")
        sim.inject("estop")
        sim.run(200)
        self.assertEqual(sim.mission.state.value, "FAULT")
        self.neutral(sim)
        sim.inject("estop", False)
        sim.run(1000)
        self.assertFalse(sim.mcu.armed)

    def test_lost_p5_link(self):
        sim, _ = self.start()
        self.armed(sim)
        self.reach(sim, "APPROACH")
        sim.inject("comm_loss")
        sim.run(1100)
        self.assertEqual(sim.mission.state.value, "FAULT")
        self.assertFalse(sim.mcu.armed)
        self.neutral(sim)


@unittest.skipUnless(P6, "set RIVA_P6_PATH to the unpacked P6-Mission folder")
class VideoReplay(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.video = self.dir / "in.mp4"
        writer = cv2.VideoWriter(str(self.video), cv2.VideoWriter_fourcc(*"mp4v"), 10, (320, 240))
        for _ in range(100):
            writer.write(np.zeros((240, 320, 3), np.uint8))
        writer.release()

    def tearDown(self):
        self.tmp.cleanup()

    def test_replay_writes_stamped_log_and_never_claims_collection(self):
        out = self.dir / "run"
        summary = runner.replay_video(P6, self.video, CentredBox(), out)
        rows = [json.loads(line) for line in (out / "observations.jsonl").read_text().splitlines()]
        self.assertEqual(len(rows), 100)
        self.assertEqual([r["capture_timestamp_ms"] for r in rows[:3]], [0, 100, 200])
        self.assertIn("APPROACH", summary["states"])
        self.assertNotIn("COLLECT", summary["states"])
        self.assertEqual(summary["collected"], 0)
        self.assertEqual(summary["mode"], "SIMULATION")
        self.assertTrue((out / "annotated.mp4").stat().st_size > 0)
        self.assertTrue((out / "event_log.json").is_file())

    def test_scripted_intake_signal_reaches_collect(self):
        summary = runner.replay_video(P6, self.video, CentredBox(), self.dir / "run2", ready_after_ms=500)
        self.assertIn("COLLECT", summary["states"])
        self.assertEqual(summary["collected"], 0)
        self.assertEqual(summary["scripted_ready_after_ms"], 500)

    def test_existing_output_folder_refused(self):
        with self.assertRaises(FileExistsError):
            runner.replay_video(P6, self.video, CentredBox(), self.dir)


if __name__ == "__main__":
    unittest.main()
