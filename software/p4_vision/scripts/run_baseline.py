"""Pretrained YOLOX-S baseline on still images, optionally scored against YOLO labels.

Writes every prediction per image (down to --log-floor), latency, and annotated
samples. Ground truth has one class, `litter`, so the scores measure "did a box
land on labelled litter", not bottle accuracy. Not a validated litter detector.
"""
import argparse
import json
import platform
import random
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from riva_vision.pipeline import VisionPipeline  # noqa: E402
from riva_vision.yolox_detector import YoloxDetector  # noqa: E402


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[0] + a[2], b[0] + b[2]), min(a[1] + a[3], b[1] + b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    return inter / (a[2] * a[3] + b[2] * b[3] - inter)


def match(predictions, truth, threshold=0.5):
    """Greedy one-to-one matching, highest confidence first. Returns true positives."""
    free, hits = list(truth), 0
    for d in sorted(predictions, key=lambda d: -d.confidence):
        best = max(free, key=lambda t: iou(d.bbox, t), default=None)
        if best is not None and iou(d.bbox, best) >= threshold:
            free.remove(best)
            hits += 1
    return hits


def truth_boxes(path, w, h):
    rows = [list(map(float, l.split()[1:])) for l in path.read_text().splitlines() if l.strip()]
    return [((cx - bw / 2) * w, (cy - bh / 2) * h, bw * w, bh * h) for cx, cy, bw, bh in rows]


def stats(values):
    return {k: round(float(v), 3) for k, v in zip(
        ("mean", "median", "p95", "max"),
        (np.mean(values), np.median(values), np.percentile(values, 95), np.max(values)))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", type=Path, required=True)
    ap.add_argument("--labels", type=Path)
    ap.add_argument("--weights", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--confidence", type=float, default=0.35)
    ap.add_argument("--log-floor", type=float, default=0.10)
    ap.add_argument("--samples", type=int, default=12)
    ap.add_argument("--limit", type=int, default=0, help="random subset (seed 27); 0 = all")
    a = ap.parse_args()

    images = sorted(p for p in a.images.rglob("*")
                    if p.suffix.lower() in {".jpg", ".jpeg", ".png"} and not p.name.startswith("._"))
    if a.limit and a.limit < len(images):
        images = sorted(random.Random(27).sample(images, a.limit))
    a.out.mkdir(parents=True, exist_ok=True)
    detector = YoloxDetector(a.weights, labels=("bottle",), confidence=a.log_floor)
    detector.detect_all(cv2.imread(str(images[0])))  # warm-up, not timed

    chosen = set(random.Random(27).sample(images, min(a.samples, len(images))))
    det_ms, track_ms, total_ms, classes = [], [], [], {}
    truth_total = 0
    score = {k: [0, 0] for k in ("bottle_class", "any_class")}  # hits, predictions
    empty_total = empty_with_fp = 0
    run_start = time.perf_counter()
    with (a.out / "predictions.jsonl").open("x") as log:
        for index, path in enumerate(images):
            t0 = time.perf_counter()
            frame = cv2.imread(str(path))
            h, w = frame.shape[:2]
            t1 = time.perf_counter()
            predictions = detector.detect_all(frame)
            t2 = time.perf_counter()
            kept = [d for d in predictions if d.confidence >= a.confidence]
            bottles = detector.select(kept)
            # Stills are unrelated frames: a fresh pipeline each time, timing only.
            target, _ = VisionPipeline(a.confidence).process(bottles, w, h, index)
            t3 = time.perf_counter()
            log.write(json.dumps({
                "image": path.name, "width": w, "height": h,
                "detector_ms": round((t2 - t1) * 1000, 3),
                "detections": [{"label": d.label, "confidence": round(d.confidence, 4),
                                "bbox_xywh": [round(v, 1) for v in d.bbox]} for d in predictions],
                "target": target.to_dict()}) + "\n")
            det_ms.append((t2 - t1) * 1000)
            track_ms.append((t3 - t2) * 1000)
            total_ms.append((time.perf_counter() - t0) * 1000)
            for d in kept:
                classes[d.label] = classes.get(d.label, 0) + 1
            truth = []
            if a.labels:
                truth = truth_boxes(a.labels / (path.stem + ".txt"), w, h)
                truth_total += len(truth)
                for key, preds in (("bottle_class", bottles), ("any_class", kept)):
                    score[key][0] += match(preds, truth)
                    score[key][1] += len(preds)
                if not truth:
                    empty_total += 1
                    empty_with_fp += bool(bottles)
            if path in chosen:
                for x, y, bw, bh in truth:
                    cv2.rectangle(frame, (int(x), int(y)), (int(x + bw), int(y + bh)), (0, 0, 255), 2)
                for d in kept:
                    x, y, bw, bh = map(int, d.bbox)
                    cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 0), 3)
                    cv2.putText(frame, f"{d.label} {d.confidence:.2f}", (x, max(20, y - 6)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
                cv2.imwrite(str(a.out / f"sample_{path.stem}.jpg"), cv2.resize(frame, (960, round(h * 960 / w))))
    elapsed = time.perf_counter() - run_start

    summary = {
        "kind": "pretrained baseline (COCO YOLOX-S), not custom-trained, not synthetic",
        "images": len(images), "confidence": a.confidence, "nms_iou": detector.nms,
        "machine": f"{platform.machine()} macOS {platform.mac_ver()[0]}, OpenCV {cv2.__version__}, CPU",
        "detector_ms": stats(det_ms), "tracking_ms": stats(track_ms), "per_image_ms": stats(total_ms),
        "throughput_images_per_s": round(len(images) / elapsed, 3),
        "predictions_by_class": dict(sorted(classes.items(), key=lambda kv: -kv[1])),
    }
    if a.labels:
        summary["ground_truth_boxes"] = truth_total
        summary["scores_iou50"] = {
            key: {"predictions": n, "true_positives": tp, "false_positives": n - tp,
                  "missed_ground_truth": truth_total - tp,
                  "precision": round(tp / n, 4) if n else None,
                  "recall_vs_all_litter": round(tp / truth_total, 4) if truth_total else None}
            for key, (tp, n) in score.items()}
        summary["negative_images"] = empty_total
        summary["negative_images_with_bottle_prediction"] = empty_with_fp
    (a.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
