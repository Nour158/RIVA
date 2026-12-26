"""OpenCV DNN adapter for the OpenCV Zoo YOLOX-S ONNX model (COCO classes).

Pre/post-processing follows opencv_zoo models/object_detection_yolox
(Apache-2.0), commit a74cdfad: RGB input, top-left letterbox padded with 114,
0-255 floats, score = objectness * class probability, class-aware NMS on xywh.
The reference's objThreshold is unused by its NMS call, so it is not exposed here.

This is a generic pretrained detector, NOT a validated floating-waste detector.
"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .tracker import Detection

COCO_CLASSES = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush",
)
INPUT_SIZE = 640
STRIDES = (8, 16, 32)


def letterbox(rgb, size=INPUT_SIZE):
    ratio = min(size / rgb.shape[0], size / rgb.shape[1])
    h, w = int(rgb.shape[0] * ratio), int(rgb.shape[1] * ratio)
    padded = np.full((size, size, 3), 114.0, np.float32)
    padded[:h, :w] = cv2.resize(rgb, (w, h), interpolation=cv2.INTER_LINEAR).astype(np.float32)
    return padded, ratio


def anchors(size=INPUT_SIZE):
    grids, strides = [], []
    for stride in STRIDES:
        n = size // stride
        xv, yv = np.meshgrid(np.arange(n), np.arange(n))
        grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
        strides.append(np.full((n * n, 1), stride))
    return np.concatenate(grids), np.concatenate(strides)


def decode(output, ratio, width, height, confidence, nms, grid, stride, names=COCO_CLASSES):
    """Raw (N, 5 + classes) network output -> Detection list in original-image pixels."""
    if output.shape[1] != 5 + len(names):
        raise ValueError(f"model output is for {output.shape[1] - 5} classes, but {len(names)} classes were given")
    centres = (output[:, :2] + grid) * stride
    sizes = np.exp(output[:, 2:4]) * stride
    scores = output[:, 4:5] * output[:, 5:]
    class_ids = scores.argmax(1)
    best = scores[np.arange(len(scores)), class_ids]
    mask = best >= confidence
    if not mask.any():
        return []
    boxes = np.concatenate([centres - sizes / 2, sizes], 1)[mask]
    best, class_ids = best[mask], class_ids[mask]
    keep = cv2.dnn.NMSBoxesBatched(boxes.tolist(), best.tolist(), class_ids.tolist(), confidence, nms)
    found = []
    for i in np.asarray(keep, dtype=int).reshape(-1):
        x, y, w, h = boxes[i] / ratio
        x1, y1 = max(0.0, x), max(0.0, y)
        x2, y2 = min(float(width), x + w), min(float(height), y + h)
        if x2 > x1 and y2 > y1:
            found.append(Detection(
                (float(x1), float(y1), float(x2 - x1), float(y2 - y1)),
                float(min(1.0, best[i])), names[class_ids[i]]))
    return sorted(found, key=lambda d: -d.confidence)


class YoloxDetector:
    def __init__(self, weights, labels=("bottle",), confidence=0.35, nms=0.5,
                 classes=COCO_CLASSES, channels="rgb"):
        """Defaults match the zoo model. Custom official-YOLOX exports need channels="bgr"."""
        if channels not in ("rgb", "bgr"):
            raise ValueError("channels must be rgb or bgr")
        self.classes, self.channels = tuple(classes), channels
        path = Path(weights).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"Local model weights not found: {path}")
        self.labels = None
        if labels is not None:
            self.labels = {label.strip().casefold() for label in labels if label.strip()}
            unknown = self.labels - set(self.classes)
            if not self.labels or unknown:
                raise ValueError(f"Requested labels not in the model classes: {sorted(unknown)}")
        self.confidence, self.nms = confidence, nms
        self.net = cv2.dnn.readNet(str(path))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self.grid, self.stride = anchors()

    def detect_all(self, frame):
        """Every class above the confidence threshold."""
        image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB) if self.channels == "rgb" else frame
        padded, ratio = letterbox(image)
        self.net.setInput(padded.transpose(2, 0, 1)[np.newaxis])
        output = self.net.forward(self.net.getUnconnectedOutLayersNames())[0][0]
        return decode(output, ratio, frame.shape[1], frame.shape[0],
                      self.confidence, self.nms, self.grid, self.stride, self.classes)

    def select(self, detections):
        return [d for d in detections if self.labels is None or d.label in self.labels]

    def detect(self, frame):
        return self.select(self.detect_all(frame))


def from_deployment(path, confidence=None):
    """Build the detector described by a frozen deployment.json kept beside its model.

    Pass `confidence` only to apply a stricter consumer's gate, such as P6's minimum.
    """
    path = Path(path).expanduser()
    frozen = json.loads(path.read_text(encoding="utf-8"))
    model = path.parent / frozen["model"]
    if hashlib.sha256(model.read_bytes()).hexdigest() != frozen["model_sha256"]:
        raise ValueError(f"{model} is not the model these thresholds were frozen for")
    return YoloxDetector(model, tuple(frozen["classes"]),
                         frozen["confidence"] if confidence is None else confidence,
                         frozen["nms"], classes=tuple(frozen["classes"]), channels=frozen["channels"])
