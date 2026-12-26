"""The frozen deployment file must select the exact model and thresholds it was written for."""
import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from riva_vision import yolox_detector


class Deployment(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        (self.folder / "m.onnx").write_bytes(b"model")
        self.path = self.folder / "deployment.json"
        self.frozen = {"model": "m.onnx", "model_sha256": hashlib.sha256(b"model").hexdigest(),
                       "classes": ["litter"], "channels": "bgr", "confidence": 0.15, "nms": 0.45}
        self.path.write_text(json.dumps(self.frozen))

    def load(self, **options):
        with mock.patch.object(yolox_detector.cv2.dnn, "readNet"):
            return yolox_detector.from_deployment(self.path, **options)

    def test_uses_frozen_values(self):
        detector = self.load()
        self.assertEqual((detector.confidence, detector.nms, detector.classes, detector.channels),
                         (0.15, 0.45, ("litter",), "bgr"))

    def test_consumer_gate_can_be_stricter(self):
        detector = self.load(confidence=0.5)
        self.assertEqual((detector.confidence, detector.nms), (0.5, 0.45))

    def test_refuses_a_different_model(self):
        (self.folder / "m.onnx").write_bytes(b"another")
        with self.assertRaises(ValueError):
            self.load()


if __name__ == "__main__":
    unittest.main()
