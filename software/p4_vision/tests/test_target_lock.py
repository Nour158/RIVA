import unittest

from riva_vision.pipeline import VisionPipeline
from riva_vision.tracker import Detection


def box(x, confidence=.9):
    return Detection((x, 100, 40, 60), confidence, "bottle")


def run(pipeline, frames):
    return [pipeline.process(f, 640, 480, i)[0] for i, f in enumerate(frames)]


class TargetLockTests(unittest.TestCase):
    def test_intermittent_detection_keeps_identity(self):
        out = run(VisionPipeline(), [[box(100)], [], [box(105)], [], [], [box(110)]])
        self.assertEqual([t.status for t in out],
                         ["new", "held", "reacquired", "held", "held", "reacquired"])
        self.assertEqual({t.track_id for t in out if t.valid}, {0})

    def test_held_frames_never_emit_stale_geometry(self):
        held = run(VisionPipeline(), [[box(100)], []])[1]
        self.assertFalse(held.valid)
        self.assertFalse(held.aligned)
        for value in (held.track_id, held.bbox_xywh, held.horizontal_error,
                      held.confidence, held.label):
            self.assertIsNone(value)

    def test_no_switch_during_transient_failure(self):
        out = run(VisionPipeline(), [[box(100), box(400, .5)], [box(400, .99)],
                                     [box(102, .6), box(400, .99)]])
        self.assertEqual([t.status for t in out], ["new", "held", "reacquired"])
        self.assertEqual(out[2].track_id, out[0].track_id)

    def test_disappearance_reports_lost_then_new_target(self):
        out = run(VisionPipeline(target_hold_frames=2),
                  [[box(100), box(400, .5)]] + [[box(400, .5)]] * 4)
        self.assertEqual([t.status for t in out], ["new", "held", "held", "lost", "new"])
        self.assertNotEqual(out[4].track_id, out[0].track_id)

    def test_everything_disappears(self):
        out = run(VisionPipeline(target_hold_frames=1), [[box(100)], [], [], []])
        self.assertEqual([t.status for t in out], ["new", "held", "lost", "none"])

    def test_zero_hold(self):
        out = run(VisionPipeline(target_hold_frames=0), [[box(100)], [], [box(100)]])
        self.assertEqual([t.status for t in out], ["new", "lost", "new"])

    def test_hold_longer_than_tracker_memory(self):
        out = run(VisionPipeline(max_missed=1, target_hold_frames=4),
                  [[box(100)], [], [], [], [], [box(100)]])
        self.assertEqual(out[-1].status, "reacquired")
        self.assertEqual(out[-1].track_id, out[0].track_id)

    def test_negative_hold_rejected(self):
        with self.assertRaises(ValueError):
            VisionPipeline(target_hold_frames=-1)


if __name__ == "__main__":
    unittest.main()
