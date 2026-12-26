"""Run P4 against Mohanad's P6 (which contains Jaslim's P5 fake MCU). SIMULATION ONLY.

    python -m integration.run_p6_replay pond  --p6 P6-Mission --out results/p6_pond
    python -m integration.run_p6_replay video --p6 P6-Mission --out results/p6_video \\
        --source clip.mp4 --weights model.onnx

pond:  closed loop. Boxes are computed from P6's simulated pond (no detector), tracked by the real P4 code.
video: open loop. A real detector runs on recorded video; the simulated boat cannot change the picture.

P6 and P5 are imported unchanged. The operator, the boat, the sensors and the intake are simulated.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import statistics
import sys
import time
import uuid
from pathlib import Path

import cv2

from riva_vision.pipeline import VisionPipeline
from riva_vision.tracker import Detection


def load_p6(path=None):
    path = Path(path or os.environ.get("RIVA_P6_PATH") or "")
    if not (path / "simulation.py").is_file():
        raise FileNotFoundError("Give the unpacked P6-Mission folder with --p6 or RIVA_P6_PATH")
    sys.dont_write_bytecode = True  # leave the teammate's folder as it was
    if str(path.resolve()) not in sys.path:
        sys.path.insert(0, str(path.resolve()))
    from simulation import Simulation
    return Simulation


class P4Vision:
    """Takes the place of P6's mock vision: same methods, but the real P4 pipeline behind them."""
    simulated = True
    max_distance = 80.0

    def __init__(self, sim, confidence=None):
        self.clock, self.world = sim.clock, sim.world
        # Same threshold as P6, so P4 never locks a target that P6 is bound to reject.
        self.confidence = sim.cfg.min_confidence if confidence is None else confidence
        self.hidden = self.silent = False
        self.latency_ms = 0
        self.latest = None
        self.rows, self._queue = [], []
        self.restart()

    def restart(self):
        self.pipeline = VisionPipeline(confidence_threshold=self.confidence, max_distance=self.max_distance)
        self.stream_id = uuid.uuid4().hex
        self.frame = 0
        self._queue = []

    def item_for_track(self, track_id):
        return None

    def observe(self, boxes, width, height, stamp_ms, delay_ms=0):
        from p4_adapter import observation_from_target
        target, _ = self.pipeline.process(boxes, width, height, self.frame, stamp_ms, self.stream_id)
        self.frame += 1
        row = target.to_dict()
        self.rows.append(row)
        observation = observation_from_target(row, row["capture_timestamp_ms"], simulated=self.simulated)
        self._queue.append((stamp_ms + delay_ms + self.latency_ms, observation))
        return target

    def capture(self, now):
        raise NotImplementedError

    def poll(self):
        now = self.clock.now_ms
        self.capture(now)
        ready = [o for due, o in self._queue if due <= now]
        self._queue = [(due, o) for due, o in self._queue if due > now]
        if ready:
            self.latest = ready[-1]
        return ready


class PondVision(P4Vision):
    """Boxes projected from the simulated pond into a pretend 640x480 camera."""
    max_distance = 200.0
    HALF_FOV, RANGE_M = math.radians(35), 6.0

    def __init__(self, sim, confidence=None, period_ms=100):
        self.period_ms = period_ms
        self._tracks = {}
        super().__init__(sim, confidence)

    def restart(self):
        super().restart()
        self._tracks = {}

    def item_for_track(self, track_id):
        return next((i for i in self.world.items if i.item_id == self._tracks.get(track_id)), None)

    def capture(self, now):
        if self.silent or now % self.period_ms:
            return
        boxes, ids = [], []
        for item in [] if self.hidden else self.world.items:
            distance, bearing = self.world.relative(item)
            if 0.2 < distance <= self.RANGE_M and abs(bearing) < self.HALF_FOV:
                cx = 320 - 320 / math.tan(self.HALF_FOV) * math.tan(bearing)
                size = min(200.0, 90 / distance)
                box = (cx - size / 2, min(480 - size, 180 + 170 / distance), size, size)
                boxes.append(Detection(box, 0.86, "litter"))
                ids.append(item.item_id)
        target = self.observe(boxes, 640, 480, now)
        for box, item_id in zip(boxes, ids):  # remember which pond item the selected track is
            if target.valid and abs(box.centroid[0] / 320 - 1 - target.horizontal_error) < 0.02:
                self._tracks[target.track_id] = item_id


class VideoVision(P4Vision):
    """Detector output for recorded video. A frame's capture time is its position in the video (replay time)."""
    simulated = False

    def __init__(self, sim, video, detector, confidence=None, measured_latency=False, writer_path=None):
        self.cap = cv2.VideoCapture(str(video))
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open video {video}")
        fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.fps = fps if 1 <= fps <= 240 else 30.0
        self.detector, self.measured_latency = detector, measured_latency
        self.writer_path, self.writer = writer_path, None
        self.sim = sim
        self.detector_ms = []
        self.done = False
        self._next = None
        super().__init__(sim, confidence)

    def _read(self):
        ok, frame = self.cap.read()
        if not ok:
            self.done = True
            return None
        return round(self.cap.get(cv2.CAP_PROP_POS_MSEC)), frame

    def capture(self, now):
        while not self.done:
            self._next = self._next or self._read()
            if self._next is None or self._next[0] > now:
                return
            (stamp, frame), self._next = self._next, None
            if self.silent:
                continue
            began = time.perf_counter()
            boxes = [] if self.hidden else self.detector.detect(frame)
            took = (time.perf_counter() - began) * 1000
            self.detector_ms.append(took)
            height, width = frame.shape[:2]
            target = self.observe(boxes, width, height, stamp, round(took) if self.measured_latency else 0)
            self._draw(frame, boxes, target)

    def _draw(self, frame, boxes, target):
        if self.writer_path is None:
            return
        for d in boxes:
            x, y, w, h = map(int, d.bbox)
            cv2.rectangle(frame, (x, y), (x + w, y + h),
                          (0, 220, 120) if tuple(d.bbox) == target.bbox_xywh else (220, 160, 0), 2)
        o = self.sim.mcu.o
        for row, text in enumerate((f"SIMULATION  {self.sim.mission.state.value}",
                                    f"P5 left {o.left:+.2f} right {o.right:+.2f} conveyor {o.conveyor:.2f}")):
            scale = max(1.0, frame.shape[1] / 640)  # stay readable on large frames
            cv2.putText(frame, text, (int(10 * scale), int(22 * scale * (row + 1))), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55 * scale, (255, 255, 255), max(2, int(2 * scale)))
        if self.writer is None:
            self.writer = cv2.VideoWriter(str(self.writer_path), cv2.VideoWriter_fourcc(*"mp4v"), self.fps,
                                          (frame.shape[1], frame.shape[0]))
            if not self.writer.isOpened():
                raise RuntimeError("Could not create annotated video")
        self.writer.write(frame)

    def close(self):
        self.cap.release()
        if self.writer is not None:
            self.writer.release()


def attach(sim, vision):
    sim.vision = vision
    sim.nav.tracked_item = vision.item_for_track
    return sim, vision


def pond_simulation(p6_path=None, **options):
    sim = load_p6(p6_path)()
    return attach(sim, PondVision(sim, **options))


def start_and_arm(sim, limit_ms=8000):
    """The scripted operator: start preflight, and arm only once P6 says it is ready."""
    sim.run(300)
    sim.operator("start")
    if not sim.run_until(lambda s: s.mission.phase == "READY_TO_ARM", limit_ms):
        return False
    sim.operator("arm")
    return True


def script_intake_signal(sim, after_ms):
    """Video cannot show the boat arriving, so report 'collection ready' after this long in APPROACH."""
    real_status, since = sim.nav.status, [None]

    def status():
        current = real_status()
        if sim.mission.state.value != "APPROACH":
            since[0] = None
            return current
        since[0] = sim.clock.now_ms if since[0] is None else since[0]
        if current and sim.clock.now_ms - since[0] >= after_ms:
            return dataclasses.replace(current, collection_ready=True)
        return current

    sim.nav.status = status


def _drive(sim, keep_going):
    """Step the mission with the scripted operator; return the states visited in order."""
    states = [sim.mission.state.value]
    started = armed = False
    while keep_going():
        if not started and sim.clock.now_ms >= 300:
            sim.operator("start")
            started = True
        elif not armed and sim.mission.phase == "READY_TO_ARM":
            sim.operator("arm")
            armed = True
        sim.step()
        if sim.mission.state.value != states[-1]:
            states.append(sim.mission.state.value)
    return states


def _save(out, sim, vision, states, extra):
    summary = {"mode": "SIMULATION", "states": states, "collected": sim.mission.collected,
               "frames": len(vision.rows), "confidence_threshold": vision.confidence,
               "last_vision_rejection": sim.mission.gate.last_rejection, **extra}
    (out / "observations.jsonl").write_text(
        "".join(json.dumps(row, allow_nan=False) + "\n" for row in vision.rows), encoding="utf-8")
    sim.log.export(out)
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def replay_video(p6_path, video, detector, out, confidence=None, measured_latency=False, ready_after_ms=None):
    out = Path(out)
    if out.exists():
        raise FileExistsError(f"Choose a new output folder: {out}")
    sim = load_p6(p6_path)()
    out.mkdir(parents=True)
    vision = VideoVision(sim, video, detector, confidence, measured_latency, out / "annotated.mp4")
    attach(sim, vision)
    if ready_after_ms is not None:
        script_intake_signal(sim, ready_after_ms)
    try:
        states = _drive(sim, lambda: not vision.done)
    finally:
        vision.close()
    if not vision.rows:
        raise RuntimeError("No frames processed")
    budget = sim.cfg.vision_max_age_ms
    return _save(out, sim, vision, states, {
        "source": str(video), "time_base": "video position (replay)",
        "detector_ms_median": round(statistics.median(vision.detector_ms), 1),
        "detector_ms_max": round(max(vision.detector_ms), 1),
        "frames_slower_than_p6_budget": sum(ms > budget for ms in vision.detector_ms),
        "p6_budget_ms": budget, "measured_latency_applied": measured_latency,
        "scripted_ready_after_ms": ready_after_ms})


def run_pond(p6_path, out, duration_ms=40000):
    out = Path(out)
    if out.exists():
        raise FileExistsError(f"Choose a new output folder: {out}")
    sim, vision = pond_simulation(p6_path)
    sim.world.add_ahead()
    out.mkdir(parents=True)
    states = _drive(sim, lambda: sim.clock.now_ms < duration_ms and not sim.mission.collected)
    return _save(out, sim, vision, states, {"source": "simulated pond, no detector", "time_base": "simulated"})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=("pond", "video"))
    ap.add_argument("--p6", help="unpacked P6-Mission folder (or set RIVA_P6_PATH)")
    ap.add_argument("--out", required=True, help="new output folder")
    ap.add_argument("--source", help="video mode: recorded video file")
    ap.add_argument("--weights", help="video mode: YOLOX .onnx")
    ap.add_argument("--deployment", help="video mode: frozen deployment.json instead of --weights")
    ap.add_argument("--classes", default="litter", help="model classes in order, or 'coco' for the zoo model")
    ap.add_argument("--channels", choices=("rgb", "bgr"), default="bgr", help="zoo model: rgb")
    ap.add_argument("--labels", default="litter", help="classes to keep; P6 accepts litter and bottle")
    ap.add_argument("--confidence", type=float, help="default: P6's minimum")
    ap.add_argument("--measured-latency", action="store_true",
                    help="deliver each frame to P6 as late as detection really took on this machine")
    ap.add_argument("--ready-after-ms", type=int, help="script an 'at intake' signal after this long in APPROACH")
    a = ap.parse_args()
    if a.mode == "pond":
        summary = run_pond(a.p6, a.out)
    else:
        if not a.source or bool(a.weights) == bool(a.deployment) or not Path(a.source).is_file():
            ap.error("video mode needs an existing --source file and one of --weights or --deployment")
        from riva_vision.yolox_detector import COCO_CLASSES, YoloxDetector, from_deployment
        sim_cfg_confidence = a.confidence
        if sim_cfg_confidence is None:
            load_p6(a.p6)
            from interfaces import MissionConfig
            sim_cfg_confidence = MissionConfig.load().min_confidence
        if a.deployment:
            # Frozen model and NMS; the confidence gate stays at P6's minimum.
            detector = from_deployment(a.deployment, sim_cfg_confidence)
        else:
            classes = COCO_CLASSES if a.classes == "coco" else tuple(c.strip() for c in a.classes.split(","))
            detector = YoloxDetector(a.weights, a.labels.split(","), sim_cfg_confidence,
                                     classes=classes, channels=a.channels)
        summary = replay_video(a.p6, a.source, detector, a.out, sim_cfg_confidence,
                               a.measured_latency, a.ready_after_ms)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
