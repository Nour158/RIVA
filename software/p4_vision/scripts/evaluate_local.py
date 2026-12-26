"""Freeze thresholds on validation data, then score the frozen model once on the FML test split.

    python scripts/evaluate_local.py val  --onnx M.onnx --data <single_sets> --out DIR
    python scripts/evaluate_local.py test --onnx M.onnx --data <single_sets> --out DIR

`val` writes deployment.json next to the model. `test` reads it, never changes it, and refuses to run twice.

Selection rule (fixed before any result was seen): highest F1 at IoU 0.5 over the whole validation split,
confidence 0.05..0.90 in steps of 0.05 and NMS 0.45 / 0.50 / 0.65; a tie goes to the higher confidence.
AP is COCO AP with confidence 0.001 and NMS 0.65, the same protocol used during training.
"""
import argparse
import csv
import json
import random
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "colab")]
import riva_colab as rc  # noqa: E402
from riva_vision.yolox_detector import anchors, decode, letterbox  # noqa: E402

CONFIDENCES = [round(0.05 * i, 2) for i in range(1, 19)]
NMS_VALUES = (0.45, 0.5, 0.65)
P6_MINIMUM = 0.5


def predict(onnx, data, part, nms_values):
    """One forward pass per image; boxes down to confidence 0.001 for each NMS value."""
    with open(ROOT / f"splits/fml_by_date/{part}.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    net = cv2.dnn.readNet(str(onnx))
    grid, stride = anchors()
    items = []
    for i, row in enumerate(rows, 1):
        frame = cv2.imread(str(data / row["image"]))
        rc.check(frame is not None, f"cannot decode {row['image']}")
        h, w = frame.shape[:2]
        truth = [[(cx - bw / 2) * w, (cy - bh / 2) * h, bw * w, bh * h]
                 for cx, cy, bw, bh in rc.label_boxes(data, row)]
        padded, ratio = letterbox(frame)
        net.setInput(padded.transpose(2, 0, 1)[np.newaxis])
        output = net.forward(net.getUnconnectedOutLayersNames())[0][0]
        found = {n: [(list(d.bbox), d.confidence) for d in
                     decode(output.copy(), ratio, w, h, 0.001, n, grid, stride, ("litter",))]
                 for n in nms_values}
        items.append({"image": row["image"], "size": (w, h), "truth": truth, "found": found})
        if i % 200 == 0 or i == len(rows):
            print(f"  {i}/{len(rows)}", flush=True)
    return items


def match(detections, truth):
    """Greedy by score; returns (score, is_true_positive) for every detection."""
    free, out = list(truth), []
    for box, score in detections:  # already sorted by confidence
        best = max(free, key=lambda t: rc.iou(box, t), default=None)
        hit = best is not None and rc.iou(box, best) >= 0.5
        if hit:
            free.remove(best)
        out.append((score, hit))
    return out


def operating(items, nms, confidence):
    tp = predicted = total = negatives = flagged = 0
    for item in items:
        kept = [hit for score, hit in item["match"][nms] if score >= confidence]
        tp += sum(kept)
        predicted += len(kept)
        total += len(item["truth"])
        if not item["truth"]:
            negatives += 1
            flagged += bool(kept)
    precision = tp / predicted if predicted else 0.0
    recall = tp / total if total else 0.0
    return {"confidence": confidence, "nms": nms, "detections": predicted, "true_positives": tp,
            "false_positives": predicted - tp, "missed": total - tp, "precision": round(precision, 4),
            "recall": round(recall, 4),
            "f1": round(2 * precision * recall / (precision + recall), 4) if tp else 0.0,
            "negative_images": negatives, "negative_images_with_detection": flagged}


def coco_ap(items):
    truth = {"info": {}, "licenses": [], "categories": [{"id": 1, "name": "litter"}],
             "images": [], "annotations": []}
    results = []
    for i, item in enumerate(items, 1):
        truth["images"].append({"id": i, "width": item["size"][0], "height": item["size"][1]})
        for box in item["truth"]:
            truth["annotations"].append({"id": len(truth["annotations"]) + 1, "image_id": i, "category_id": 1,
                                         "bbox": box, "area": box[2] * box[3], "iscrowd": 0})
        results += [{"image_id": i, "category_id": 1, "bbox": b, "score": s} for b, s in item["found"][0.65]]
    gt = COCO()
    gt.dataset = truth
    gt.createIndex()
    scorer = COCOeval(gt, gt.loadRes(results), "bbox")
    scorer.evaluate()
    scorer.accumulate()
    scorer.summarize()
    s = scorer.stats
    keys = ("mAP50_95", "mAP50", "mAP75", "AP_small", "AP_medium", "AP_large")
    return {k: round(float(v), 4) for k, v in zip(keys, s[:6])}


def draw(data, items, nms, confidence, path):
    tiles = []
    for item in items:
        frame = cv2.imread(str(data / item["image"]))
        thick = max(2, frame.shape[1] // 400)
        for x, y, w, h in item["truth"]:
            cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), (0, 0, 255), thick)
        for (x, y, w, h), score in item["found"][nms]:
            if score >= confidence:
                cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), (0, 255, 0), thick)
                cv2.putText(frame, f"{score:.2f}", (int(x), max(30, int(y) - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                            frame.shape[1] / 1100, (0, 255, 0), thick)
        tiles.append(cv2.resize(frame, (640, 360)))
    while len(tiles) % 2:
        tiles.append(np.zeros((360, 640, 3), np.uint8))
    sheet = np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)])
    banner = np.zeros((50, sheet.shape[1], 3), np.uint8)
    cv2.putText(banner, f"red = FML label (CC BY 4.0)   green = RIVA model, conf >= {confidence}", (10, 33),
                cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
    cv2.imwrite(str(path), np.vstack([banner, sheet]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part", choices=("val", "test"))
    for name in ("onnx", "data", "out"):
        ap.add_argument(f"--{name}", required=True)
    a = ap.parse_args()
    onnx, data, out = Path(a.onnx), Path(a.data), Path(a.out)
    frozen_path = onnx.parent / "deployment.json"
    report_path = out / f"{a.part}_report.json"
    if report_path.exists():
        ap.error(f"{report_path} exists; the {a.part} split was already scored")
    sha = rc.digest(onnx)
    frozen = None
    if a.part == "test":
        rc.check(frozen_path.is_file(), "freeze thresholds with `val` first")
        frozen = json.loads(frozen_path.read_text())
        rc.check(frozen["model_sha256"] == sha, "the model differs from the one the thresholds were frozen for")
    elif frozen_path.exists():
        ap.error(f"{frozen_path} exists: thresholds are already frozen")
    out.mkdir(parents=True, exist_ok=True)

    nms_values = NMS_VALUES if a.part == "val" else tuple(sorted({frozen["nms"], 0.65}))
    items = predict(onnx, data, a.part, nms_values)
    for item in items:
        item["match"] = {n: match(item["found"][n], item["truth"]) for n in nms_values}
    report = {"split": f"fml_by_date/{a.part}", "scored_at": datetime.now().isoformat(timespec="seconds"),
              "model": onnx.name, "model_sha256": sha, "images": len(items),
              "boxes": sum(len(i["truth"]) for i in items), "path": "OpenCV DNN, CPU", **coco_ap(items)}

    if a.part == "val":
        sweep = [operating(items, n, c) for n in NMS_VALUES for c in CONFIDENCES]
        with open(out / "val_threshold_sweep.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(sweep[0]))
            writer.writeheader()
            writer.writerows(sweep)
        best = max(sweep, key=lambda r: (r["f1"], r["confidence"]))
        report["chosen"] = best
        report["at_p6_minimum_0.5"] = operating(items, best["nms"], P6_MINIMUM)
        frozen = {"model": onnx.name, "model_sha256": sha, "classes": ["litter"], "channels": "bgr",
                  "confidence": best["confidence"], "nms": best["nms"],
                  "selected_on": "fml_by_date validation split only", "frozen_at": report["scored_at"],
                  "rule": "max F1 at IoU 0.5; tie to higher confidence"}
        frozen_path.write_text(json.dumps(frozen, indent=2) + "\n")
    else:
        report["frozen"] = frozen
        report["at_frozen_threshold"] = operating(items, frozen["nms"], frozen["confidence"])
        report["at_p6_minimum_0.5"] = operating(items, frozen["nms"], P6_MINIMUM)
        dates = sorted({Path(i["image"]).name.split("_")[1] for i in items})
        report["by_recording_date"] = {}
        for date in dates:
            part = [i for i in items if Path(i["image"]).name.split("_")[1] == date]
            report["by_recording_date"][date] = {
                "images": len(part), **operating(part, frozen["nms"], frozen["confidence"])}
        nms, conf = frozen["nms"], frozen["confidence"]
        labelled = [i for i in items if i["truth"]]
        draw(data, random.Random(27).sample(labelled, 8), nms, conf, out / "examples_random_test_images.jpg")
        missed = sorted(labelled, key=lambda i: -(len(i["truth"]) - sum(
            h for s, h in i["match"][nms] if s >= conf)))
        draw(data, missed[:6], nms, conf, out / "examples_most_missed_test_images.jpg")
        (out / "test_predictions.json").write_text(json.dumps(
            [{"image": i["image"], "detections": [{"bbox": b, "score": s} for b, s in i["found"][nms]
                                                  if s >= 0.05]} for i in items]))
    report_path.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
