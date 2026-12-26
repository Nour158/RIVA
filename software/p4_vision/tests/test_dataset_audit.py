import tempfile
import unittest
from pathlib import Path
from scripts.audit_dataset import audit

class AuditTests(unittest.TestCase):
    def test_pairs_duplicates_and_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            im=Path(tmp)/"images"; lab=Path(tmp)/"labels"
            im.mkdir();lab.mkdir()
            for name,content in [("a",b"same"),("b",b"same"),("c",b"3"),("d",b"4")]:
                (im/(name+".jpg")).write_bytes(content)
            (lab/"a.txt").write_text("0 .5 .5 .2 .3\n")
            (lab/"b.txt").write_text("0 .2 .2 .8 .3\n")
            (lab/"c.txt").write_text("")
            result=audit(im,lab)
            self.assertEqual(result["image_count"],4)
            self.assertEqual(result["paired_count"],3)
            self.assertEqual(result["valid_annotations_by_class"],{0:1})
            self.assertEqual(result["missing_labels"],["d.jpg"])
            self.assertEqual(result["empty_label_images"],["c.jpg"])
            self.assertEqual(len(result["invalid_annotations"]),1)
            self.assertEqual(result["exact_duplicate_images"],[["a.jpg","b.jpg"]])
