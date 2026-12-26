"""Import an exported RIVA YOLOX-S .onnx and check it on this machine.

    python scripts/check_trained_model.py --onnx ~/Downloads/riva_yolox_s_fml_by_date.onnx \\
        --out NEW_FOLDER [--video clip.mp4] [--p6 P6-Mission]

Steps: copy into models/riva_yolox_s/ (never overwrites), load, run a sample of VALIDATION images,
time the detector, and replay a video through P6. The held-out test split is never read, and the sample
figures are a sanity check, not an accuracy evaluation (use the Colab test report for that).
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import platform
import random
import shutil
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from riva_vision.yolox_detector import YoloxDetector, from_deployment  # noqa: E402

DATA = Path("data/fml_version2/single_sets")


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def import_model(onnx, folder):
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / Path(onnx).name
    if target.exists():
        if sha256(target) != sha256(onnx):
            raise FileExistsError(f"{target} exists with different content; rename the new file")
    else:
        shutil.copy2(onnx, target)
    return target


def truth_boxes(label_file, width, height):
    boxes = []
    for line in Path(label_file).read_text().split("\n"):
        if line.strip():
            _, cx, cy, w, h = map(float, line.split()[:5])
            boxes.append(((cx - w / 2) * width, (cy - h / 2) * height, w * width, h * height))
    return boxes


def iou(a, b):
    x = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    y = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    inter = x * y
    return inter / (a[2] * a[3] + b[2] * b[3] - inter) if inter else 0.0


def check_images(detector, rows, data, confidences, out):
    times, stats, best = [], {c: [0, 0] for c in confidences}, (0.0, None)
    total, drawn = 0, []
    for i, row in enumerate(rows):
        frame = cv2.imread(str(data / row["image"]))
        if frame is None:
            raise FileNotFoundError(data / row["image"])
        if i == 0:
            for _ in range(3):
                detector.detect(frame)  # warm-up, not timed
        began = time.perf_counter()
        found = detector.detect(frame)
        times.append((time.perf_counter() - began) * 1000)
        height, width = frame.shape[:2]
        truth = truth_boxes(data / row["label"], width, height)
        total += len(truth)
        for c in confidences:
            free = list(truth)
            for d in (d for d in found if d.confidence >= c):
                stats[c][0] += 1
                match = max(free, key=lambda t: iou(d.bbox, t), default=None)
                if match is not None and iou(d.bbox, match) >= 0.5:
                    free.remove(match)
                    stats[c][1] += 1
        if found and found[0].confidence > best[0]:
            best = (found[0].confidence, frame.copy())
        if truth and len(drawn) < 6:
            for x, y, w, h in truth:
                cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), (0, 0, 255), 2)
            for d in (d for d in found if d.confidence >= confidences[0]):
                x, y, w, h = map(int, d.bbox)
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            drawn.append(cv2.resize(frame, (640, 360)))
    if len(drawn) == 6:
        cv2.imwrite(str(out / "sample_sheet_red_truth_green_model.jpg"),
                    np.vstack([np.hstack(drawn[i:i + 2]) for i in (0, 2, 4)]))
    latency = {"frames": len(times), "median_ms": round(statistics.median(times), 1),
               "p95_ms": round(float(np.percentile(times, 95)), 1), "max_ms": round(max(times), 1),
               "over_300ms": sum(t > 300 for t in times)}
    sample = {"images": len(rows), "true_boxes": total,
              "by_confidence": {str(c): {"detections": p, "matched_iou_0.5": h,
                                         "precision": round(h / p, 3) if p else None,
                                         "recall": round(h / total, 3) if total else None}
                                for c, (p, h) in stats.items()}}
    return latency, sample, best[1]


def still_clip(frame, path, seconds=6, fps=10):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (frame.shape[1], frame.shape[0]))
    if not writer.isOpened():
        raise RuntimeError("Could not create the clip")
    for _ in range(seconds * fps):
        writer.write(frame)
    writer.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--out", required=True, help="new folder for the results")
    ap.add_argument("--expect-sha256", help="value printed by the Colab export cell")
    ap.add_argument("--video", help="recorded footage for the P6 replay")
    ap.add_argument("--p6", help="unpacked P6-Mission folder; without it the replay is skipped")
    ap.add_argument("--data", default=str(DATA), help="FML single_sets folder")
    ap.add_argument("--manifest", default=str(ROOT / "splits/fml_by_date/val.csv"))
    ap.add_argument("--samples", type=int, default=200)
    ap.add_argument("--models-dir", default=str(ROOT / "models/riva_yolox_s"))
    a = ap.parse_args()

    if Path(a.manifest).name == "test.csv":
        ap.error("the test split is reserved for the final evaluation")
    digest = sha256(a.onnx)
    if a.expect_sha256 and digest != a.expect_sha256.lower():
        ap.error(f"SHA-256 mismatch: file is {digest}")
    out = Path(a.out)
    if out.exists():
        ap.error(f"choose a new output folder: {out}")

    model = import_model(a.onnx, Path(a.models_dir))
    frozen = model.parent / "deployment.json"
    if frozen.is_file():
        detector = from_deployment(frozen)
    else:
        detector = YoloxDetector(str(model), ["litter"], 0.35, classes=("litter",), channels="bgr")
    detector.detect(np.zeros((640, 640, 3), np.uint8))  # fails here if this is not a one-class export
    out.mkdir(parents=True)
    with open(a.manifest, newline="") as f:
        rows = list(csv.DictReader(f))
    rows = random.Random(27).sample(rows, min(a.samples, len(rows)))
    latency, sample, best_frame = check_images(detector, rows, Path(a.data), (detector.confidence, 0.5), out)

    report = {"checked_at": datetime.now().isoformat(timespec="seconds"), "model": model.name, "sha256": digest,
              "sha256_matched_expected": bool(a.expect_sha256), "machine": f"{platform.machine()} {platform.system()}",
              "opencv": cv2.__version__, "detector": "OpenCV DNN, CPU", "latency": latency,
              "confidence": detector.confidence, "nms": detector.nms,
              "validation_sample_sanity_check": sample, "video": None}
    video, kind = a.video, "recorded footage supplied by the user"
    if video is None and best_frame is not None:
        video, kind = out / "still_image_clip.mp4", "ONE validation image repeated (not footage)"
        still_clip(best_frame, video)
    if a.p6 and video:
        from integration.run_p6_replay import replay_video
        detector.confidence = 0.5  # P6's minimum
        summary = replay_video(a.p6, video, detector, out / "p6_replay", 0.5, measured_latency=True,
                               ready_after_ms=1000)
        report["video"] = {"input": kind, **summary}
    else:
        report["video"] = {"skipped": "no --p6 folder" if not a.p6 else "model found nothing to build a clip from"}
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
