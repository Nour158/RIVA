"""Logic behind train_yolox_fml.ipynb, kept here so it can be tested off Colab."""
import csv
import hashlib
import json
import random
import sys
from pathlib import Path

import cv2
import numpy as np

PARTS = ("train", "val", "test")
FOLDER = {"train": "train2017", "val": "val2017", "test": "test2017"}


class IntegrityError(RuntimeError):
    pass


def check(condition, message):
    if not condition:
        raise IntegrityError(message)


def digest(path, algo="sha256"):
    h = hashlib.new(algo)
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 22), b""):
            h.update(block)
    return h.hexdigest()


def check_torchvision():
    """The installed torchvision must be built for this torch and run its ops on the GPU."""
    from importlib.metadata import requires, version
    import torch
    import torchvision
    from packaging.requirements import Requirement
    check(hasattr(torchvision, "ops"), "torchvision is not the real package")
    pins = [r for r in map(Requirement, requires("torchvision") or []) if r.name == "torch"]
    check(pins and all(r.specifier.contains(torch.__version__, prereleases=True) for r in pins),
          f"torchvision {version('torchvision')} needs {[str(r) for r in pins]}, torch is {torch.__version__}")
    boxes = torch.tensor([[0., 0., 10., 10.], [1., 1., 11., 11.], [50., 50., 60., 60.]], device="cuda")
    scores = torch.tensor([.9, .8, .7], device="cuda")
    check(torchvision.ops.nms(boxes, scores, .5).tolist() == [0, 2], "torchvision NMS result is wrong on CUDA")
    keep = torchvision.ops.batched_nms(boxes, scores, torch.tensor([0, 1, 0], device="cuda"), .5)
    check(keep.tolist() == [0, 1, 2], "torchvision batched NMS result is wrong on CUDA")
    return {"torch": torch.__version__, "torchvision": torchvision.__version__}


def read_manifest(inputs, dataset, part):
    with open(Path(inputs) / dataset / f"{part}.csv", newline="") as f:
        return list(csv.DictReader(f))


def verify_inputs(inputs):
    """Every file matches MANIFEST.json; splits have the stated sizes and share nothing."""
    inputs = Path(inputs)
    manifest = json.loads((inputs / "MANIFEST.json").read_text())
    for name, sha in manifest["files"].items():
        check((inputs / name).is_file(), f"missing input {name}")
        check(digest(inputs / name) == sha, f"changed input {name}")
    for dataset, info in manifest["datasets"].items():
        groups, images, labels = [], [], []
        for part in PARTS:
            rows = read_manifest(inputs, dataset, part)
            want = info[part]
            check(len(rows) == want["images"], f"{dataset}/{part}: {len(rows)} images, expected {want['images']}")
            check(sum(int(r["boxes"]) for r in rows) == want["boxes"], f"{dataset}/{part}: box total differs")
            groups.append({r["group"] for r in rows})
            images += [r["image"] for r in rows]
            labels += [r["label"] for r in rows if r["label"]]
        check(sum(map(len, groups)) == len(set().union(*groups)), f"{dataset}: a group is in two splits")
        check(len(images) == len(set(images)), f"{dataset}: an image is listed twice")
        check(len(labels) == len(set(labels)), f"{dataset}: a label is listed twice")
    return manifest


def label_boxes(root, row):
    if not row["label"]:
        return []
    boxes = []
    for line in (Path(root) / row["label"]).read_text().splitlines():
        if line.strip():
            fields = line.split()
            check(len(fields) == 5 and fields[0] == "0", f"bad label line in {row['label']}: {line!r}")
            cx, cy, w, h = map(float, fields[1:])
            check(0 <= cx <= 1 and 0 <= cy <= 1 and 0 < w <= 1 and 0 < h <= 1
                  and min(cx - w / 2, cy - h / 2) >= -1e-5 and max(cx + w / 2, cy + h / 2) <= 1 + 1e-5,
                  f"box out of range in {row['label']}")
            boxes.append((cx, cy, w, h))
    return boxes


def build_coco(root, inputs, dataset, coco_dir, limit=None, parts=PARTS):
    """COCO layout YOLOX expects. Fails on the first missing or inconsistent file."""
    root, coco_dir = Path(root), Path(coco_dir)
    (coco_dir / "annotations").mkdir(parents=True, exist_ok=True)
    for part in parts:
        rows = read_manifest(inputs, dataset, part)
        if limit:
            rows = random.Random(27).sample(rows, min(limit[part], len(rows)))
        folder = coco_dir / FOLDER[part]
        folder.mkdir(exist_ok=True)
        images, anns = [], []
        for i, row in enumerate(rows, 1):
            src = (root / row["image"]).resolve()
            check(src.is_file(), f"missing image {row['image']}")
            img = cv2.imread(str(src))
            check(img is not None, f"cannot decode {row['image']}")
            h, w = img.shape[:2]
            boxes = label_boxes(root, row)
            check(len(boxes) == int(row["boxes"]), f"box count differs for {row['image']}")
            name = f"{row['group']}__{src.name}"
            if not (folder / name).exists():
                (folder / name).symlink_to(src)
            images.append({"id": i, "file_name": name, "width": w, "height": h})
            for cx, cy, bw, bh in boxes:
                box = [(cx - bw / 2) * w, (cy - bh / 2) * h, bw * w, bh * h]
                anns.append({"id": len(anns) + 1, "image_id": i, "category_id": 1, "bbox": box,
                             "area": box[2] * box[3], "iscrowd": 0})
        (coco_dir / "annotations" / f"instances_{FOLDER[part]}.json").write_text(json.dumps({
            "info": {}, "licenses": [], "images": images, "annotations": anns,
            "categories": [{"id": 1, "name": "litter"}]}))
        print(part, len(images), "images", len(anns), "boxes")


EXP = '''import yolox.layers
from pycocotools.cocoeval import COCOeval
from yolox.exp import Exp as Base

# YOLOX compiles its fast COCOeval with -std=c++14 on first use, too old for current PyTorch.
# The evaluator imports this name at call time, so it gets standard pycocotools instead.
yolox.layers.COCOeval_opt = COCOeval


class Exp(Base):
    def __init__(self):
        super().__init__()
        self.depth, self.width = 0.33, 0.50  # YOLOX-S
        self.num_classes = 1
        self.data_dir = {data_dir!r}
        self.train_ann = "instances_train2017.json"
        self.val_ann = "instances_val2017.json"  # test2017 is never read during training
        self.input_size = self.test_size = ({size}, {size})
        self.max_epoch, self.warmup_epochs, self.no_aug_epochs = {epochs}, {warmup}, {no_aug}
        self.eval_interval, self.print_interval, self.seed = {interval}, {log_every}, {seed}
        self.data_num_workers, self.multiscale_range = 2, {multiscale}
        self.exp_name = {name!r}
        self.output_dir = {out!r}

    def get_trainer(self, args):
        from yolox.core import Trainer

        class PlainNumbers(Trainer):
            # COCOeval returns numpy scalars, which torch.load(weights_only=True) rejects.
            def save_ckpt(self, ckpt_name, update_best_ckpt=False, ap=None):
                self.best_ap = float(self.best_ap)
                super().save_ckpt(ckpt_name, update_best_ckpt, None if ap is None else float(ap))

        return PlainNumbers(self, args)
'''


def write_exp(path, **values):
    Path(path).write_text(EXP.format(**values))


def load_model(exp_file, checkpoint):
    import torch
    from yolox.exp import get_exp
    exp = get_exp(str(exp_file), None)
    model = exp.get_model().eval()
    state = torch.load(checkpoint, map_location="cpu", weights_only=True)
    model.load_state_dict(state["model"])
    model.head.decode_in_inference = False  # raw grid output, as the adapter expects
    return exp, model


def export_onnx(exp_file, checkpoint, onnx_path):
    import torch
    exp, model = load_model(exp_file, checkpoint)
    torch.onnx.export(model, torch.zeros(1, 3, *exp.test_size), str(onnx_path), opset_version=11,
                      input_names=["images"], output_names=["output"], dynamo=False)
    return digest(onnx_path)


def parity(exp_file, checkpoint, onnx_path, image_paths, tolerance=0.01):
    """Same input tensor through PyTorch (CPU) and OpenCV DNN; raw outputs must agree."""
    import torch
    from riva_vision.yolox_detector import letterbox
    _, model = load_model(exp_file, checkpoint)
    net = cv2.dnn.readNet(str(onnx_path))
    worst = 0.0
    for path in image_paths:
        padded, _ = letterbox(cv2.imread(str(path)))  # BGR, as YOLOX trains
        blob = np.ascontiguousarray(padded.transpose(2, 0, 1)[np.newaxis])
        with torch.no_grad():
            reference = model(torch.from_numpy(blob)).numpy()
        net.setInput(blob)
        output = net.forward(net.getUnconnectedOutLayersNames())[0]
        check(output.shape == reference.shape, f"shape {output.shape} != {reference.shape}")
        worst = max(worst, float(np.abs(output - reference).max()))
    check(worst <= tolerance, f"ONNX/OpenCV differs from PyTorch by {worst}")
    return {"images": len(image_paths), "max_abs_difference": worst, "tolerance": tolerance}


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[0] + a[2], b[0] + b[2]), min(a[1] + a[3], b[1] + b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    return inter / (a[2] * a[3] + b[2] * b[3] - inter)


def evaluate(onnx_path, coco_json, image_dir, out_dir, operating_confidence=0.35, samples=12):
    """Score the deployed path (OpenCV adapter). Refuses to run twice into one folder."""
    from pycocotools.coco import COCO
    from pycocotools.cocoeval import COCOeval
    from riva_vision.yolox_detector import YoloxDetector
    out_dir = Path(out_dir)
    report_path = out_dir / "test_report.json"
    check(not report_path.exists(), f"{report_path} exists: the test set was already evaluated")
    out_dir.mkdir(parents=True, exist_ok=True)
    detector = YoloxDetector(onnx_path, labels=None, confidence=0.001, nms=0.65,
                             classes=("litter",), channels="bgr")
    truth = COCO(str(coco_json))
    chosen = set(random.Random(27).sample(truth.getImgIds(), min(samples, len(truth.getImgIds()))))
    results, hits, predicted, total = [], 0, 0, 0
    negatives, negatives_flagged = 0, 0
    for image in truth.dataset["images"]:
        frame = cv2.imread(str(Path(image_dir) / image["file_name"]))
        check(frame is not None, f"cannot decode {image['file_name']}")
        found = detector.detect_all(frame)
        results += [{"image_id": image["id"], "category_id": 1, "bbox": list(d.bbox),
                     "score": d.confidence} for d in found]
        kept = [d for d in found if d.confidence >= operating_confidence]
        free = [a["bbox"] for a in truth.loadAnns(truth.getAnnIds(imgIds=image["id"]))]
        total += len(free)
        predicted += len(kept)
        if not free:
            negatives += 1
            negatives_flagged += bool(kept)
        if image["id"] in chosen:
            for x, y, w, h in free:
                cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), (0, 0, 255), 2)
            for d in kept:
                x, y, w, h = map(int, d.bbox)
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(frame, f"{d.confidence:.2f}", (x, max(15, y - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.imwrite(str(out_dir / f"overlay_{image['file_name']}"), frame)
        for d in kept:  # already sorted by confidence
            best = max(free, key=lambda t: iou(d.bbox, t), default=None)
            if best is not None and iou(d.bbox, best) >= 0.5:
                free.remove(best)
                hits += 1
    ap50 = ap = 0.0
    if results:
        scorer = COCOeval(truth, truth.loadRes(results), "bbox")
        scorer.evaluate()
        scorer.accumulate()
        scorer.summarize()
        ap, ap50 = float(scorer.stats[0]), float(scorer.stats[1])
    report = {
        "model_sha256": digest(onnx_path), "images": len(truth.getImgIds()), "boxes": total,
        "mAP50": ap50, "mAP50_95": ap, "operating_confidence": operating_confidence,
        "precision_iou50": hits / predicted if predicted else None,
        "recall_iou50": hits / total if total else None,
        "negative_images": negatives, "negative_images_with_detection": negatives_flagged,
        "evaluated_through": "OpenCV DNN adapter; AP uses confidence 0.001, NMS 0.65",
    }
    report_path.write_text(json.dumps(report, indent=2) + "\n")
    return report


def plot_curves(run_dir, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
    events = EventAccumulator(str(Path(run_dir) / "tensorboard"), size_guidance={"scalars": 0})
    events.Reload()
    tags = events.Tags()["scalars"]
    losses = [t for t in tags if t.startswith("train/") and "loss" in t]
    scores = [t for t in tags if t.startswith("val/")]
    check(losses, "no training losses were logged")
    figure, axes = plt.subplots(1, 2, figsize=(12, 4))
    for axis, group, title in ((axes[0], losses, "training loss"), (axes[1], scores, "validation AP")):
        for tag in group:
            points = events.Scalars(tag)
            axis.plot([p.step for p in points], [p.value for p in points], label=tag.split("/")[1], marker=".")
        axis.set_title(title)
        axis.set_xlabel("iteration" if title == "training loss" else "epoch")
        if group:
            axis.legend()
    figure.tight_layout()
    figure.savefig(out_png, dpi=120)
    plt.close(figure)


if __name__ == "__main__":
    print(verify_inputs(sys.argv[1])["datasets"])
