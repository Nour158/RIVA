"""Optional real-image detector adapter; model weights must be supplied locally."""
from pathlib import Path
from .tracker import Detection

class YoloDetector:
    def __init__(self, weights, labels=("bottle",), confidence=0.35, image_size=640, device="cpu"):
        path=Path(weights).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"Local model weights not found: {path}")
        from ultralytics import YOLO
        self.model = YOLO(str(path))
        self.labels = {label.strip().casefold() for label in labels if label.strip()}
        names=self.model.names
        names=names.values() if isinstance(names,dict) else names
        available={str(n).casefold() for n in names}
        if not self.labels or not self.labels <= available:
            raise ValueError(f"Requested labels not found in model: {self.labels-available}; available: {sorted(available)}")
        self.confidence=confidence
        self.image_size=image_size
        self.device=device

    def detect(self, frame):
        results=self.model.predict(source=frame,conf=self.confidence,imgsz=self.image_size,
                                   device=self.device,verbose=False)
        out=[]
        for result in results:
            boxes=result.boxes
            if boxes is None:
                continue
            for xyxy, conf, cls in zip(boxes.xyxy.cpu().tolist(),boxes.conf.cpu().tolist(),boxes.cls.cpu().tolist()):
                label=str(result.names[int(cls)])
                if label.casefold() not in self.labels:
                    continue
                x1,y1,x2,y2=xyxy
                if x2>x1 and y2>y1:
                    out.append(Detection((x1,y1,x2-x1,y2-y1),conf,label))
        return out
