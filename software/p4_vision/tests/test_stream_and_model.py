"""Stream metadata, model-loading options and the class-count check. No P6 needed."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

from riva_vision import demo
from riva_vision import yolox_detector
from riva_vision.pipeline import VisionPipeline
from riva_vision.tracker import Detection

BOX = Detection((100, 100, 50, 50), .9, "litter")


class TargetMetadata(unittest.TestCase):
    def test_defaults_are_none(self):
        target, _ = VisionPipeline().process([BOX], 640, 480, 0)
        self.assertIsNone(target.capture_timestamp_ms)
        self.assertIsNone(target.stream_id)

    def test_metadata_on_valid_and_invalid_targets(self):
        pipeline = VisionPipeline()
        for index, boxes in enumerate(([BOX], [])):
            target, _ = pipeline.process(boxes, 640, 480, index, capture_timestamp_ms=100 + index, stream_id="s1")
            self.assertEqual((target.capture_timestamp_ms, target.stream_id), (100 + index, "s1"))

    def test_bad_metadata_rejected(self):
        for kwargs in ({"capture_timestamp_ms": -1}, {"capture_timestamp_ms": 1.5}, {"stream_id": ""}):
            with self.assertRaises(ValueError):
                VisionPipeline().process([], 640, 480, 0, **kwargs)


class ClassCount(unittest.TestCase):
    def test_output_width_must_match_class_list(self):
        grid, stride = yolox_detector.anchors()
        output = np.zeros((len(grid), 6), np.float32)  # one-class model
        with self.assertRaisesRegex(ValueError, "1 classes"):
            yolox_detector.decode(output, 1.0, 640, 640, .5, .5, grid, stride)  # 80 COCO names
        self.assertEqual(yolox_detector.decode(output, 1.0, 640, 640, .5, .5, grid, stride, ("litter",)), [])


class FakeDetector:
    seen = None

    def __init__(self, weights, labels, confidence, **options):
        FakeDetector.seen = dict(labels=list(labels), confidence=confidence, **options)

    def detect_all(self, frame):
        return [BOX]

    def select(self, detections):
        return detections


class DemoCommandLine(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.video = self.dir / "in.mp4"
        writer = cv2.VideoWriter(str(self.video), cv2.VideoWriter_fourcc(*"mp4v"), 10, (320, 240))
        for _ in range(4):
            writer.write(np.zeros((240, 320, 3), np.uint8))
        writer.release()

    def tearDown(self):
        self.tmp.cleanup()

    def run_demo(self, name, *extra):
        log = self.dir / f"{name}.jsonl"
        argv = ["demo", "--backend", "yolox", "--source", str(self.video), "--weights", "w.onnx",
                "--output", str(self.dir / f"{name}.mp4"), "--log", str(log), *extra]
        with mock.patch.object(sys, "argv", argv), \
                mock.patch.object(yolox_detector, "YoloxDetector", FakeDetector), mock.patch("builtins.print"):
            demo.main()
        return [json.loads(line) for line in log.read_text().splitlines()]

    def test_model_options_reach_detector(self):
        self.run_demo("a", "--classes", "litter", "--channels", "bgr", "--labels", "litter", "--confidence", "0.5")
        self.assertEqual(FakeDetector.seen, {"labels": ["litter"], "confidence": .5,
                                             "classes": ("litter",), "channels": "bgr"})

    def test_default_model_options_unchanged(self):
        self.run_demo("b")
        self.assertEqual(FakeDetector.seen, {"labels": ["bottle"], "confidence": .35})

    def test_file_uses_replay_time_and_new_stream_id_per_run(self):
        first = self.run_demo("c", "--start-ms", "1000")
        second = self.run_demo("d")
        times = [row["capture_timestamp_ms"] for row in first]
        self.assertEqual(times, [1000, 1100, 1200, 1300])
        self.assertEqual({row["timestamp_source"] for row in first}, {"media"})
        self.assertEqual(len({row["stream_id"] for row in first}), 1)
        self.assertNotEqual(first[0]["stream_id"], second[0]["stream_id"])

    def test_monotonic_source_and_fixed_stream_id(self):
        rows = self.run_demo("e", "--timestamp-source", "monotonic", "--stream-id", "cam0")
        times = [row["capture_timestamp_ms"] for row in rows]
        self.assertEqual(times, sorted(times))
        self.assertGreater(times[0], 0)
        self.assertEqual({row["stream_id"] for row in rows}, {"cam0"})


if __name__ == "__main__":
    unittest.main()
