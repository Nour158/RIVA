"""Core processing. No ROS, CV library, or motor driver dependency."""
from dataclasses import dataclass, asdict
from math import isfinite
from .tracker import Detection, CentroidTracker

@dataclass(frozen=True)
class Target:
    valid: bool
    track_id: int | None = None
    label: str | None = None
    confidence: float | None = None
    bbox_xywh: tuple | None = None
    horizontal_error: float | None = None
    aligned: bool = False
    frame_width: int | None = None
    frame_height: int | None = None
    frame_index: int | None = None
    # none | new | tracking | held | reacquired | lost
    status: str = "none"
    # When the frame was acquired (ms) and which camera run it belongs to; None if the caller has neither.
    capture_timestamp_ms: int | None = None
    stream_id: str | None = None

    def to_dict(self):
        return asdict(self)

class VisionPipeline:
    def __init__(self, confidence_threshold=0.35, alignment_deadband=0.10,
                 max_missed=3, max_distance=80.0, target_hold_frames=3):
        if not 0 <= confidence_threshold <= 1 or not 0 <= alignment_deadband <= 1:
            raise ValueError("invalid vision thresholds")
        if target_hold_frames < 0:
            raise ValueError("target_hold_frames must not be negative")
        self.target_hold_frames = target_hold_frames
        self.target_missed = 0
        self.confidence_threshold = confidence_threshold
        self.alignment_deadband = alignment_deadband
        self.tracker = CentroidTracker(max(max_missed,target_hold_frames),max_distance)
        self.target_id = None

    def process(self, detections, width, height, frame_index=None,
                capture_timestamp_ms=None, stream_id=None):
        if width <= 0 or height <= 0:
            raise ValueError("invalid image dimensions")
        if capture_timestamp_ms is not None and (type(capture_timestamp_ms) is not int or capture_timestamp_ms < 0):
            raise ValueError("capture_timestamp_ms must be a nonnegative integer")
        if stream_id is not None and (type(stream_id) is not str or not stream_id):
            raise ValueError("stream_id must be a non-empty string")
        meta = {"capture_timestamp_ms": capture_timestamp_ms, "stream_id": stream_id}
        filtered = []
        for d in detections:
            if d.confidence < self.confidence_threshold:
                continue
            # Clamp partially visible boxes and reject out-of-frame boxes.
            x,y,w,h = d.bbox
            x1,y1=max(0,x),max(0,y)
            x2,y2=min(width,x+w),min(height,y+h)
            if x2 > x1 and y2 > y1:
                filtered.append(Detection((x1,y1,x2-x1,y2-y1),d.confidence,d.label))
        visible = self.tracker.update(filtered)

        def unavailable(status):
            # No box, error or ID: a held or lost target is never a current observation.
            return Target(False,frame_width=width,frame_height=height,
                          frame_index=frame_index,status=status,**meta),visible

        status = "tracking"
        if self.target_id is not None and self.target_id not in visible:
            self.target_missed += 1
            if self.target_missed <= self.target_hold_frames:
                return unavailable("held")
            # Report the loss for one frame; select again on the next.
            self.target_id = None
            self.target_missed = 0
            return unavailable("lost")
        if self.target_id is None:
            if not visible:
                return unavailable("none")
            # Highest confidence, then smallest horizontal displacement, then ID.
            self.target_id = min(visible,key=lambda tid:(
                -visible[tid].detection.confidence,
                abs(visible[tid].detection.centroid[0]-width/2),tid))
            status = "new"
        elif self.target_missed:
            status = "reacquired"
        self.target_missed = 0
        d = visible[self.target_id].detection
        error = (d.centroid[0]-width/2)/(width/2)
        return Target(True,self.target_id,d.label,d.confidence,d.bbox,error,
                      abs(error)<=self.alignment_deadband,width,height,frame_index,status,**meta),visible
