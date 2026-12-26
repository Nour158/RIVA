import math
import unittest

import numpy as np

from riva_vision.yolox_detector import COCO_CLASSES, anchors, decode, letterbox

GRID, STRIDE = anchors()


def raw(entries):
    """Network output encoding the given (cx, cy, w, h, class, score) boxes (letterbox pixels)."""
    out = np.zeros((len(GRID), 85), np.float32)
    for cx, cy, w, h, cls, score in entries:
        stride = 8
        i = int(cy // stride) * 80 + int(cx // stride)
        while out[i, 4]:
            i += 1
        out[i, 0] = cx / stride - GRID[i, 0]
        out[i, 1] = cy / stride - GRID[i, 1]
        out[i, 2:4] = math.log(w / stride), math.log(h / stride)
        out[i, 4] = 1.0
        out[i, 5 + cls] = score
    return out


def run(entries, confidence=.35):
    return decode(raw(entries), 1 / 3, 1920, 1080, confidence, .5, GRID, STRIDE)


class YoloxTests(unittest.TestCase):
    def test_class_mapping(self):
        self.assertEqual(len(COCO_CLASSES), 80)
        self.assertEqual(COCO_CLASSES[39], "bottle")
        self.assertEqual(COCO_CLASSES[8], "boat")

    def test_anchor_count(self):
        self.assertEqual(len(GRID), 80 * 80 + 40 * 40 + 20 * 20)

    def test_letterbox_pads_bottom(self):
        padded, ratio = letterbox(np.zeros((1080, 1920, 3), np.uint8))
        self.assertAlmostEqual(ratio, 1 / 3)
        self.assertEqual((padded[359, 0, 0], padded[360, 0, 0]), (0.0, 114.0))

    def test_coordinates_return_to_original_pixels(self):
        (d,) = run([(100, 200, 40, 60, 39, .9)])
        np.testing.assert_allclose(d.bbox, (240, 510, 120, 180), rtol=1e-4)
        self.assertEqual(d.label, "bottle")

    def test_nms_suppresses_same_class_only(self):
        same = run([(100, 100, 40, 40, 39, .9), (101, 100, 40, 40, 39, .8)])
        different = run([(100, 100, 40, 40, 39, .9), (101, 100, 40, 40, 41, .8)])
        self.assertEqual(len(same), 1)
        self.assertEqual(sorted(d.label for d in different), ["bottle", "cup"])

    def test_nms_keeps_disjoint_boxes(self):
        # Would be wrongly suppressed if x2,y2 were passed to NMS as width,height.
        self.assertEqual(len(run([(500, 300, 20, 20, 39, .9), (530, 300, 20, 20, 39, .8)])), 2)

    def test_threshold_and_clipping(self):
        self.assertEqual(run([(100, 100, 40, 40, 39, .2)]), [])
        (d,) = run([(5, 5, 40, 40, 39, .9)])
        self.assertEqual(d.bbox[:2], (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
