"""SIMULATED P4 provider. It projects known pond items into a pretend camera: no detector is running.

Fields match Andrew's V0.2 Target.to_dict(). The timestamp is simulated; P4 V0.2 does not supply one yet.
"""
from __future__ import annotations

import math

from interfaces import VisionObservation


class MockVision:
    WIDTH, HEIGHT = 640, 480
    HALF_FOV = math.radians(35)
    RANGE_M = 6.0
    PERIOD_MS = 100
    DEADBAND = 0.10

    def __init__(self, clock, world):
        self.clock, self.world = clock, world
        self.hidden = self.silent = self.flicker = False
        self.latency_ms = 0
        self.confidence = 0.86
        self.label = "mock_litter"
        self.tamper = None                    # test hook: function(observation) -> observation
        self.frame = 0
        self.tracks: dict[int, int] = {}      # track_id -> item_id
        self._current = None                  # (track_id, item_id)
        self._missed = 0
        self._next_track = 0
        self._queue: list[VisionObservation] = []
        self.latest: VisionObservation | None = None

    def item_for_track(self, track_id):
        item_id = self.tracks.get(track_id)
        return next((i for i in self.world.items if i.item_id == item_id), None)

    def _select(self):
        """Keep the current target while it is visible, otherwise take the nearest: one selected target."""
        if self.hidden or (self.flicker and self.frame % 3 == 0):
            return None
        seen = {}
        for item in self.world.items:
            distance, bearing = self.world.relative(item)
            if 0.2 < distance <= self.RANGE_M and abs(bearing) < self.HALF_FOV:
                seen[item.item_id] = (distance, bearing)
        if not seen:
            return None
        if self._current and self._current[1] in seen:
            item_id = self._current[1]
        else:
            item_id = min(seen, key=lambda i: (seen[i][0], i))
            self.tracks[self._next_track] = item_id
            self._current = (self._next_track, item_id)
            self._next_track += 1
        return seen[item_id]

    def restart(self):
        """Simulate a P4 process restart: frame and track numbers begin again at zero."""
        self.frame = self._next_track = self._missed = 0
        self.tracks, self._current, self._queue = {}, None, []

    def poll(self) -> list[VisionObservation]:
        now = self.clock.now_ms
        if not self.silent and now % self.PERIOD_MS == 0:
            self._queue.append(self._capture(now))
            self.frame += 1
        ready = [o for o in self._queue if o.source_timestamp_ms + self.latency_ms <= now]
        self._queue = [o for o in self._queue if o not in ready]
        if self.tamper:
            ready = [self.tamper(o) for o in ready]
        if ready:
            self.latest = ready[-1]
        return ready

    def _capture(self, now):
        found = self._select()
        base = dict(frame_width=self.WIDTH, frame_height=self.HEIGHT, frame_index=self.frame)
        if found is None:
            self._missed += 1
            if self._missed > 3:
                self._current = None
            target = dict(valid=False, track_id=None, label=None, confidence=None, bbox_xywh=None,
                          horizontal_error=None, aligned=False, **base)
        else:
            self._missed = 0
            distance, bearing = found
            half = self.WIDTH / 2
            cx = half - half / math.tan(self.HALF_FOV) * math.tan(bearing)
            size = min(200.0, 90 / distance)
            # Clip to the frame like P4, then derive the error from the clipped box.
            x1, x2 = max(0.0, cx - size / 2), min(float(self.WIDTH), cx + size / 2)
            y = min(self.HEIGHT - size, 180 + 170 / distance)
            error = ((x1 + x2) / 2 - half) / half
            target = dict(valid=True, track_id=self._current[0], label=self.label,
                          confidence=self.confidence, bbox_xywh=(x1, y, x2 - x1, size),
                          horizontal_error=error, aligned=abs(error) <= self.DEADBAND, **base)
        return VisionObservation.from_p4(target, source_timestamp_ms=now, simulated=True)
