"""Adapted from VisionGuard_AI/tracker.py (user-provided source).
Current-frame observations are distinguished from retained/missed tracks.
"""
from dataclasses import dataclass
from math import hypot, isfinite

@dataclass(frozen=True)
class Detection:
    bbox: tuple[float, float, float, float]  # x, y, width, height in pixels
    confidence: float
    label: str

    def __post_init__(self):
        if len(self.bbox) != 4 or not all(isfinite(v) for v in self.bbox):
            raise ValueError("invalid bounding box")
        if self.bbox[2] <= 0 or self.bbox[3] <= 0:
            raise ValueError("bounding box dimensions must be positive")
        if not isfinite(self.confidence) or not 0 <= self.confidence <= 1:
            raise ValueError("confidence outside [0, 1]")

    @property
    def centroid(self):
        x, y, w, h = self.bbox
        return x + w / 2, y + h / 2

@dataclass
class Track:
    id: int
    detection: Detection
    missed: int = 0

    @property
    def visible(self):
        return self.missed == 0

class CentroidTracker:
    def __init__(self, max_missed=3, max_distance=80.0):
        if max_missed < 0 or max_distance <= 0:
            raise ValueError("invalid tracker settings")
        self.max_missed = max_missed
        self.max_distance = max_distance
        self.tracks: dict[int, Track] = {}
        self.next_id = 0

    def update(self, detections):
        detections = list(detections)
        # Global greedy nearest pairing, matching only same-label detections.
        candidates = []
        for tid, track in self.tracks.items():
            for idx, detection in enumerate(detections):
                if track.detection.label != detection.label:
                    continue
                d = hypot(*(a-b for a,b in zip(track.detection.centroid,detection.centroid)))
                if d <= self.max_distance:
                    candidates.append((d,tid,idx))
        used_ids, used_indices = set(), set()
        for _, tid, idx in sorted(candidates):
            if tid in used_ids or idx in used_indices:
                continue
            self.tracks[tid].detection = detections[idx]
            self.tracks[tid].missed = 0
            used_ids.add(tid)
            used_indices.add(idx)
        for tid in list(self.tracks):
            if tid not in used_ids:
                self.tracks[tid].missed += 1
                if self.tracks[tid].missed > self.max_missed:
                    del self.tracks[tid]
        for idx, detection in enumerate(detections):
            if idx not in used_indices:
                self.tracks[self.next_id] = Track(self.next_id, detection)
                self.next_id += 1
        return {tid:track for tid,track in self.tracks.items() if track.visible}
