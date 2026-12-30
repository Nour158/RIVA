"""Reaction to obstacle observations (simulated input for now).

Obstacles arrive as (range, bearing, radius) in base_link. Only those inside
the forward corridor (half-width = half beam + clearance) matter. The speed
limit falls linearly from cruise at ``slow_distance_m`` to zero at
``stop_distance_m``. If the vessel has been held for ``blocked_after_s`` the
path is declared BLOCKED and the navigator may replan (A*) or give up.

The stop distance must cover the coasting distance: with no brakes and a
forward-only thruster a 35 kg catamaran at 0.4 m/s coasts several metres
(see simulation results). Reverse thrust shortens this only if the thruster
is reversible and that has been tested.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class ObstacleParams:
    half_beam_m: float = 0.80       # wing tips at 30 deg: hinge y 0.515 + 0.5 m x sin30 = 0.77 m (Rev G CAD)
    clearance_m: float = 0.5
    slow_distance_m: float = 8.0
    stop_distance_m: float = 3.0
    blocked_after_s: float = 10.0
    release_hysteresis_m: float = 0.5   # must clear stop distance by this much to move again


@dataclass
class ObstacleObservation:
    range_m: float
    bearing_rad: float
    radius_m: float = 0.3


@dataclass
class ObstacleAssessment:
    nearest_in_corridor_m: float
    speed_limit_m_s: float
    stop: bool
    blocked: bool


class ObstacleMonitor:
    def __init__(self, params: ObstacleParams | None = None, cruise_speed_m_s: float = 0.4) -> None:
        self.p = params or ObstacleParams()
        self.cruise = cruise_speed_m_s
        self.stopped_since: float | None = None

    def assess(self, obstacles: list[ObstacleObservation], now: float) -> ObstacleAssessment:
        half_width = self.p.half_beam_m + self.p.clearance_m
        nearest = math.inf
        for o in obstacles:
            if not (math.isfinite(o.range_m) and math.isfinite(o.bearing_rad)) or o.range_m < 0:
                continue  # invalid observation is ignored (and should be reported upstream)
            x = o.range_m * math.cos(o.bearing_rad)
            y = o.range_m * math.sin(o.bearing_rad)
            if x > 0.0 and abs(y) <= half_width + o.radius_m:
                nearest = min(nearest, max(x - o.radius_m, 0.0))
        p = self.p
        holding = self.stopped_since is not None
        if nearest <= p.stop_distance_m or (holding and nearest <= p.stop_distance_m + p.release_hysteresis_m):
            limit = 0.0
        elif nearest >= p.slow_distance_m:
            limit = math.inf
        else:
            limit = self.cruise * (nearest - p.stop_distance_m) / (p.slow_distance_m - p.stop_distance_m)
        stop = limit == 0.0
        if stop:
            if self.stopped_since is None:
                self.stopped_since = now
        else:
            self.stopped_since = None
        blocked = stop and self.stopped_since is not None and now - self.stopped_since >= p.blocked_after_s
        return ObstacleAssessment(nearest, limit, stop, blocked)

    def reset(self) -> None:
        self.stopped_since = None
