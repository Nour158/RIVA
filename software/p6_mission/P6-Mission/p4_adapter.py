"""Bridges Andrew's real P4 output to P6 without changing his code.

Live pipeline:   observation_from_target(target.to_dict(), acquisition_ms)
Recorded file:   observations_from_jsonl("detections.jsonl")
"""
from __future__ import annotations

import json
from pathlib import Path

from interfaces import VisionObservation, is_number


def observation_from_target(target: dict, acquisition_ms, simulated=False) -> VisionObservation:
    """acquisition_ms must be the frame capture time on the mission clock; None makes P6 reject the frame."""
    return VisionObservation.from_p4(target, acquisition_ms, simulated)


def observations_from_jsonl(path, start_ms=0) -> list[VisionObservation]:
    """Read riva_vision.demo output. source_frame_time_ms is VIDEO time, not live acquisition time.

    It is null for live cameras, so those rows stay without a timestamp and are rejected by P6.
    """
    result = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.strip():
            row = json.loads(line)
            media_ms = row.get("source_frame_time_ms")
            stamp = start_ms + round(media_ms) if is_number(media_ms) else None
            result.append(VisionObservation.from_p4(row, stamp, simulated=False))
    return result
