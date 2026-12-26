"""Export a trained checkpoint to ONNX and check PyTorch against OpenCV DNN, on the CPU.

    PYTHONPATH=<pydeps>:<YOLOX> python scripts/export_local.py --checkpoint best_ckpt.pth --onnx NEW.onnx \\
        --data <single_sets> --report parity.json

Uses the same export code as Colab (colab/riva_colab.py). Parity images come from the validation split.
"""
import argparse
import csv
import json
import random
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "colab")]
import riva_colab as rc  # noqa: E402
from riva_vision.yolox_detector import anchors, decode, letterbox  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    for name in ("checkpoint", "onnx", "data", "report"):
        ap.add_argument(f"--{name}", required=True)
    ap.add_argument("--images", type=int, default=100)
    a = ap.parse_args()
    if Path(a.onnx).exists():
        ap.error(f"{a.onnx} exists; not overwriting")

    state = torch.load(a.checkpoint, map_location="cpu", weights_only=True)
    tensors = [v for v in state["model"].values() if torch.is_tensor(v)]
    info = {"file": Path(a.checkpoint).name, "sha256": rc.digest(a.checkpoint), "epoch": state.get("start_epoch"),
            "best_ap": state.get("best_ap"), "curr_ap": state.get("curr_ap"), "model_tensors": len(tensors),
            "all_finite": all(bool(torch.isfinite(v).all()) for v in tensors)}
    rc.check(info["all_finite"], "checkpoint holds non-finite values")

    with tempfile.TemporaryDirectory() as tmp:
        exp_file = Path(tmp) / "riva_local_exp.py"
        rc.write_exp(exp_file, data_dir=tmp, size=640, epochs=40, warmup=3, no_aug=10, interval=5,
                     log_every=20, seed=27, multiscale=5, name="local", out=tmp)
        onnx_sha = rc.export_onnx(exp_file, a.checkpoint, a.onnx)
        _, model = rc.load_model(exp_file, a.checkpoint)

        with open(ROOT / "splits/fml_by_date/val.csv", newline="") as f:
            rows = random.Random(27).sample(list(csv.DictReader(f)), a.images)
        net = cv2.dnn.readNet(a.onnx)
        grid, stride = anchors()
        worst_raw = worst_box = worst_score = 0.0
        compared = mismatched = 0
        for row in rows:
            frame = cv2.imread(str(Path(a.data) / row["image"]))
            padded, ratio = letterbox(frame)
            blob = np.ascontiguousarray(padded.transpose(2, 0, 1)[np.newaxis])
            with torch.no_grad():
                reference = model(torch.from_numpy(blob)).numpy()
            net.setInput(blob)
            output = net.forward(net.getUnconnectedOutLayersNames())[0]
            rc.check(output.shape == reference.shape, f"shape {output.shape} != {reference.shape}")
            worst_raw = max(worst_raw, float(np.abs(output - reference).max()))
            found = [decode(o[0].copy(), ratio, frame.shape[1], frame.shape[0], 0.25, 0.5, grid, stride,
                            ("litter",)) for o in (reference, output)]
            if len(found[0]) != len(found[1]):
                mismatched += 1
                continue
            for p, q in zip(*found):
                compared += 1
                worst_box = max(worst_box, float(np.abs(np.subtract(p.bbox, q.bbox)).max()))
                worst_score = max(worst_score, abs(p.confidence - q.confidence))
    result = {"checkpoint": info, "onnx": Path(a.onnx).name, "onnx_sha256": onnx_sha, "torch": torch.__version__,
              "opencv": cv2.__version__, "parity": {
                  "validation_images": len(rows), "max_raw_output_difference": worst_raw, "raw_tolerance": 0.01,
                  "detections_compared_at_conf_0.25": compared, "images_with_different_count": mismatched,
                  "max_box_difference_px": worst_box, "max_score_difference": worst_score,
                  "passed": worst_raw <= 0.01 and mismatched == 0}}
    Path(a.report).write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    rc.check(result["parity"]["passed"], "PyTorch and OpenCV disagree")


if __name__ == "__main__":
    main()
