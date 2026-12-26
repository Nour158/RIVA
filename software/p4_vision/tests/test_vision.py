import unittest
from riva_vision.tracker import Detection, CentroidTracker
from riva_vision.pipeline import VisionPipeline

def box(x,label="bottle",confidence=.9):
    return Detection((x,100,40,60),confidence,label)

class VisionTests(unittest.TestCase):
    def test_ids_persist(self):
        t=CentroidTracker()
        self.assertEqual(set(t.update([box(50),box(300)])),{0,1})
        self.assertEqual(set(t.update([box(305),box(55)])),{0,1})
        self.assertEqual(t.tracks[0].detection.bbox[0],55)

    def test_missed_track_is_not_visible(self):
        t=CentroidTracker(max_missed=2)
        t.update([box(50)])
        self.assertEqual(t.update([]),{})
        self.assertIn(0,t.tracks)
        t.update([]); t.update([])
        self.assertNotIn(0,t.tracks)

    def test_reacquire_id(self):
        t=CentroidTracker(max_missed=2)
        self.assertEqual(set(t.update([box(50)])),{0})
        t.update([])
        self.assertEqual(set(t.update([box(55)])),{0})

    def test_different_label_not_matched(self):
        t=CentroidTracker()
        t.update([box(50)])
        self.assertEqual(set(t.update([box(50,"can")])),{1})

    def test_alignment_sign_center(self):
        p=VisionPipeline(max_distance=600)
        left,_=p.process([box(100)],640,480)
        center,_=p.process([box(300)],640,480)
        right,_=p.process([box(480)],640,480)
        self.assertLess(left.horizontal_error,0)
        self.assertTrue(center.aligned)
        self.assertAlmostEqual(center.horizontal_error,0)
        self.assertGreater(right.horizontal_error,0)

    def test_missing_target_invalid(self):
        p=VisionPipeline()
        p.process([box(100)],640,480)
        target,visible=p.process([],640,480)
        self.assertFalse(target.valid)
        self.assertIsNone(target.horizontal_error)
        self.assertEqual(visible,{})

    def test_low_confidence_filtered(self):
        p=VisionPipeline(confidence_threshold=.5)
        target,_=p.process([box(100,confidence=.49)],640,480)
        self.assertFalse(target.valid)

    def test_target_lock(self):
        p=VisionPipeline()
        target,_=p.process([box(50,confidence=.8)],640,480)
        next_target,_=p.process([box(55,confidence=.6),box(300,confidence=.98)],640,480)
        self.assertEqual(target.track_id,next_target.track_id)

    def test_clipping_and_outside(self):
        p=VisionPipeline()
        target,_=p.process([box(-20),box(700)],640,480)
        self.assertEqual(target.bbox_xywh,(0,100,20,60))
        self.assertTrue(-1<=target.horizontal_error<=1)

    def test_invalid_confidence(self):
        with self.assertRaises(ValueError):
            box(100,confidence=float("nan"))

if __name__=="__main__":
    unittest.main()
