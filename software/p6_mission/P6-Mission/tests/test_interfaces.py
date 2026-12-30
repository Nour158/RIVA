import json
import os
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from tests.helpers import ROOT, armed
from interfaces import MissionConfig, VisionObservation
from mission_manager import TargetGate
from p4_adapter import observation_from_target, observations_from_jsonl

TARGET = {"valid": True, "track_id": 0, "label": "bottle", "confidence": 0.8, "bbox_xywh": (300, 100, 40, 60),
          "horizontal_error": 0.0, "aligned": True, "frame_width": 640, "frame_height": 480, "frame_index": 0}


class P4Contract(unittest.TestCase):
    def setUp(self):
        self.gate = TargetGate(MissionConfig.load())
        self.obs = VisionObservation.from_p4(TARGET, 1000, True)

    def test_good_frame(self):
        self.assertIsNone(self.gate.offer(self.obs, 1000))

    def test_rejections(self):
        cases = [({"source_timestamp_ms": None}, "NO_TIMESTAMP"), ({"source_timestamp_ms": 600}, "STALE"),
                 ({"source_timestamp_ms": 1001}, "FUTURE_TIMESTAMP"), ({"confidence": 1.2}, "BAD_CONFIDENCE"),
                 ({"bbox_xywh": (0, 0, 0, 5)}, "BAD_BBOX"), ({"horizontal_error": 0.5}, "ERROR_BBOX_MISMATCH"),
                 ({"horizontal_error": None}, "BAD_HORIZONTAL_ERROR"), ({"track_id": None}, "BAD_TRACK_ID"),
                 ({"frame_width": 0}, "BAD_FRAME_SIZE"), ({"valid": 1}, "BAD_VALID_FLAG")]
        for change, reason in cases:
            with self.subTest(reason):
                self.assertEqual(self.gate.offer(replace(self.obs, **change), 1000), reason)

    def test_duplicate_and_out_of_order_frames(self):
        self.gate.offer(replace(self.obs, frame_index=5), 1000)
        for index in (5, 4):
            self.assertEqual(self.gate.offer(replace(self.obs, frame_index=index), 1000), "OLD_OR_DUPLICATE_FRAME")

    def test_changed_track_restarts_persistence(self):
        for i in range(4):
            self.gate.offer(replace(self.obs, frame_index=i), 1000)
        self.gate.offer(replace(self.obs, frame_index=4, track_id=9), 1000)
        self.assertIsNone(self.gate.persistent_target(1000))

    def test_missing_field_is_an_error(self):
        with self.assertRaises(ValueError):
            VisionObservation.from_p4({"valid": False}, 0, True)

    def test_recorded_jsonl(self):
        rows = [{**TARGET, "source_frame_time_ms": 33.4}, {**TARGET, "source_frame_time_ms": None}]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "d.jsonl"
            path.write_text("\n".join(map(json.dumps, rows)))
            timed, untimed = observations_from_jsonl(path, start_ms=1000)
        self.assertEqual(timed.source_timestamp_ms, 1033)
        self.assertEqual(self.gate.offer(untimed, 1000), "NO_TIMESTAMP")

    @unittest.skipUnless(os.environ.get("RIVA_P4_PATH"), "set RIVA_P4_PATH to Andrew's RIVA_Vision_Handoff folder")
    def test_andrews_real_pipeline(self):
        sys.path.insert(0, os.environ["RIVA_P4_PATH"])
        from riva_vision.pipeline import VisionPipeline
        from riva_vision.tracker import Detection
        pipeline = VisionPipeline(max_distance=200)
        for n, cx in enumerate([180, 200, 220, 240, 260, None]):
            boxes = [] if cx is None else [Detection((cx - 20, 100, 40, 60), 0.8, "mock_bottle")]
            target, _ = pipeline.process(boxes, 640, 480, n)
            obs = observation_from_target(target.to_dict(), n * 100, simulated=True)
            self.assertIsNone(self.gate.offer(obs, n * 100))
            self.assertEqual(self.gate.persistent_target(n * 100) is not None, n == 4)


class P5Contract(unittest.TestCase):
    def test_single_sequence_stream(self):
        sim = armed()
        sim.run(2000)
        self.assertEqual(sim.mcu.last_seq, sim.p5._link.seq - 1)
        self.assertEqual(sim.log.of_type("P5_REJECTED"), [])

    @unittest.skipUnless(os.environ.get("RIVA_P5_NOTEBOOK"), "set RIVA_P5_NOTEBOOK to Jaslim's .ipynb file")
    def test_vendored_p5_is_jaslims_code_unchanged(self):
        sys.path.insert(0, str(ROOT / "tools"))
        from extract_p5 import build
        self.assertEqual((ROOT / "vendor" / "p5_fake_mcu.py").read_text(encoding="utf-8"), build(os.environ["RIVA_P5_NOTEBOOK"]))

    def test_only_the_adapter_touches_p5(self):
        for name in ("mission_manager.py", "dashboard.py", "dashboard_views.py"):
            path = ROOT / name
            if path.exists():
                text = path.read_text(encoding="utf-8")
                for forbidden in ("mcu.o.left =", "mcu.receive", "_link", "FakeMCU", ".p5.send(\"arm"):
                    self.assertNotIn(forbidden, text, name)


class Config(unittest.TestCase):
    def test_bad_values_are_refused(self):
        for bad in ({"persistence_frames": 0}, {"tick_ms": 50.5}, {"battery_stop_v": 12.5}, {"min_confidence": 2}):
            with self.subTest(bad), self.assertRaises(ValueError):
                MissionConfig.load(**bad)


class Documentation(unittest.TestCase):
    def test_transition_table_matches_the_code(self):
        from mission_manager import ALLOWED
        text = (ROOT / "docs" / "STATE_TRANSITIONS.md").read_text(encoding="utf-8")
        section = text.split("## Allowed transitions")[1].split("##")[0]
        rows = [r.strip("| ").split("|") for r in section.splitlines() if r.startswith("|")][2:]
        documented = {a.strip(): {t.strip() for t in b.split(",")} for a, b in rows}
        self.assertEqual(documented, {k.value: {t.value for t in v} for k, v in ALLOWED.items()})


if __name__ == "__main__":
    unittest.main()
