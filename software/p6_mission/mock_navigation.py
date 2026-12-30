"""SIMULATED Team A navigation and pond. A stand-in only: no PID, localization filter or real mixing.

Steering is a scripted left/straight/right choice. The boat moves only when P5 actually applies output.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from interfaces import NavRequest, NavStatus

ROUTE = [(6, 0), (14, 0), (14, 4), (4, 4), (4, 8), (14, 8)]
HOME = (0.0, 0.0)


@dataclass
class Waste:
    item_id: int
    x: float
    y: float
    phantom: bool = False    # looks like waste to the mock camera but can never be collected


class World:
    def __init__(self):
        self.x, self.y, self.heading = 0.0, 0.0, 0.0
        self.items: list[Waste] = []
        self._next = 0

    def add(self, x, y, phantom=False) -> Waste:
        item = Waste(self._next, x, y, phantom)
        self._next += 1
        self.items.append(item)
        return item

    def add_ahead(self, distance=4.0, side=0.6, phantom=False):
        c, s = math.cos(self.heading), math.sin(self.heading)
        return self.add(self.x + distance * c - side * s, self.y + distance * s + side * c, phantom)

    def relative(self, item):
        """Distance and bearing; positive bearing is to the left."""
        dx, dy = item.x - self.x, item.y - self.y
        return math.hypot(dx, dy), wrap(math.atan2(dy, dx) - self.heading)

    def move(self, left, right, dt_ms):
        dt = dt_ms / 1000
        self.heading = wrap(self.heading + (right - left) * 1.5 * dt)
        speed = (left + right) / 2
        self.x += speed * math.cos(self.heading) * dt
        self.y += speed * math.sin(self.heading) * dt


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class MockNavigation:
    READY_RANGE_M = 0.9

    def __init__(self, clock, world, tracked_item):
        self.clock, self.world = clock, world
        self.tracked_item = tracked_item          # function(track_id) -> Waste | None
        self.req: Optional[NavRequest] = None
        self.gps_ok = self.propulsion_ok = True
        self.obstacle = self.silent = False
        self.waypoint = 0
        self._status: Optional[NavStatus] = None

    def request(self, req: NavRequest):
        self.req = req

    def status(self):
        return self._status

    def _steer(self, error):
        if abs(error) > 0.8:
            return (-0.2, 0.2) if error > 0 else (0.2, -0.2)
        if abs(error) > 0.05:
            return (0.35, 0.55) if error > 0 else (0.55, 0.35)
        return 0.5, 0.5

    def _go(self, point):
        w = self.world
        return self._steer(wrap(math.atan2(point[1] - w.y, point[0] - w.x) - w.heading))

    def update(self):
        if self.silent:
            return
        w, req = self.world, self.req
        left = right = 0.0
        ready = home = False
        kind = req.kind if req else "HOLD"
        if kind == "SEARCH":
            if math.dist((w.x, w.y), ROUTE[self.waypoint]) < 0.4:
                self.waypoint = (self.waypoint + 1) % len(ROUTE)
            left, right = self._go(ROUTE[self.waypoint])
        elif kind == "APPROACH":
            item = self.tracked_item(req.target_track_id)
            if item:
                distance, bearing = w.relative(item)
                ready = distance <= self.READY_RANGE_M and abs(bearing) < 0.3
            if not ready and req.horizontal_error is not None:
                left, right = self._steer(-req.horizontal_error)   # positive error = target on the right
        elif kind == "COLLECT":
            left = right = 0.15
        elif kind == "RETURN":
            home = math.dist((w.x, w.y), HOME) < 0.4
            if not home:
                left, right = self._go(HOME)
        self._status = NavStatus(self.clock.now_ms, req.request_id if req else None, self.gps_ok,
                                 self.propulsion_ok, self.obstacle, ready, home, left, right,
                                 w.x, w.y, w.heading, self.waypoint)
