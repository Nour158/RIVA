"""Waypoint management and line-of-sight (LOS) guidance.

LOS guidance (Fossen, *Handbook of Marine Craft Hydrodynamics*, ch. 12):
for the path segment from waypoint k-1 to k with direction ``alpha``,
the cross-track error is ``e`` (positive to the LEFT of the path) and the
desired course is

    psi_d = alpha + atan(-e / Delta)

where ``Delta`` is the lookahead distance. Plain LOS leaves a steady
cross-track offset when a current or wind pushes the boat sideways, so the
integral LOS variant (Borhaug, Pavlov and Pettersen, 2008) is used:

    psi_d = alpha + atan(-(e + kappa*sigma) / Delta)
    d(sigma)/dt = Delta * e / (Delta^2 + (e + kappa*sigma)^2)

The integral grows slowly and is bounded by construction; it is reset at
every new segment. kappa = 0 gives plain LOS. A larger Delta gives gentler,
slower convergence; a smaller Delta converges faster but can oscillate.
The vessel is steered back onto the line instead of straight at the
waypoint, so a current or a heading disturbance does not make it "crab"
diagonally across the area.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from riva_common.angles import angle_difference, wrap_angle

Point = tuple[float, float]


@dataclass
class LosParams:
    lookahead_m: float = 3.0              # Delta; about 2-3 boat lengths
    tolerance_m: float = 0.5              # waypoint acceptance radius
    cruise_speed_m_s: float = 0.4         # design target speed (Rev G)
    min_speed_m_s: float = 0.08           # keep steerage way while turning (forward-only safe)
    slow_radius_m: float = 3.0            # start slowing this far from a waypoint
    turn_slow_heading_error_rad: float = math.radians(45.0)  # above this, crawl while turning
    pass_through_on_overshoot: bool = True  # accept a waypoint once its perpendicular is crossed
    integral_gain: float = 0.4            # kappa for integral LOS (0 = plain LOS); simulation value
    integral_limit_m: float = 3.0         # |kappa*sigma| bound (extra anti-windup)


@dataclass
class GuidanceOutput:
    desired_heading: float
    desired_speed: float
    cross_track_error: float
    distance_to_waypoint: float
    reached: bool


def los_heading(prev: Point, target: Point, pos: Point, lookahead_m: float,
                integral_term_m: float = 0.0) -> tuple[float, float]:
    """Return (desired heading, cross-track error) for the segment prev -> target.

    ``integral_term_m`` is kappa*sigma from integral LOS (0 for plain LOS).
    """
    if lookahead_m <= 0.0:
        raise ValueError("lookahead must be positive")
    dx, dy = target[0] - prev[0], target[1] - prev[1]
    if math.hypot(dx, dy) < 1e-6:
        # degenerate segment: steer directly at the target
        return math.atan2(target[1] - pos[1], target[0] - pos[0]), 0.0
    alpha = math.atan2(dy, dx)
    # cross-track error, positive when the vessel is to the LEFT of the path
    e = -(pos[0] - prev[0]) * math.sin(alpha) + (pos[1] - prev[1]) * math.cos(alpha)
    return wrap_angle(alpha + math.atan2(-(e + integral_term_m), lookahead_m)), e


def along_track(prev: Point, target: Point, pos: Point) -> float:
    """Signed distance still to go along the segment (negative once past the target)."""
    dx, dy = target[0] - prev[0], target[1] - prev[1]
    seg = math.hypot(dx, dy)
    if seg < 1e-6:
        return math.dist(pos, target)
    return ((target[0] - pos[0]) * dx + (target[1] - pos[1]) * dy) / seg


def speed_schedule(p: LosParams, distance: float, heading_error: float, is_last: bool,
                   speed_limit: float) -> float:
    """Slow down near the final waypoint and while the heading error is large."""
    v = min(p.cruise_speed_m_s, speed_limit)
    if is_last and p.slow_radius_m > 0.0:
        v *= min(1.0, distance / p.slow_radius_m)
    if abs(heading_error) > p.turn_slow_heading_error_rad:
        v = min(v, p.min_speed_m_s)
    else:
        v *= max(math.cos(heading_error), 0.0)
    return max(v, p.min_speed_m_s) if v > 0.0 else 0.0


@dataclass
class WaypointManager:
    """Ordered waypoint list with arrival detection."""

    params: LosParams = field(default_factory=LosParams)
    waypoints: list[Point] = field(default_factory=list)
    index: int = 0
    segment_start: Point = (0.0, 0.0)
    sigma: float = 0.0                    # integral-LOS state for the active segment

    def load(self, waypoints: list[Point], start: Point) -> None:
        pts = [(float(x), float(y)) for x, y in waypoints]
        if not pts:
            raise ValueError("empty waypoint list")
        if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in pts):
            raise ValueError("waypoints must be finite")
        self.waypoints, self.index, self.segment_start = pts, 0, (float(start[0]), float(start[1]))
        self.sigma = 0.0

    @property
    def active(self) -> bool:
        return self.index < len(self.waypoints)

    @property
    def current(self) -> Point:
        return self.waypoints[self.index]

    def clear(self) -> None:
        self.waypoints, self.index = [], 0

    def step(self, pos: Point, yaw: float, speed_limit: float = math.inf,
             dt: float = 0.0) -> GuidanceOutput | None:
        """Guidance for the active waypoint; advances when it is reached. None when finished.

        ``dt`` (s) advances the integral-LOS state; 0 leaves it unchanged.
        """
        p = self.params
        while self.active:
            target = self.current
            dist = math.dist(pos, target)
            overshoot = p.pass_through_on_overshoot and along_track(self.segment_start, target, pos) < 0.0
            if dist <= p.tolerance_m or (overshoot and dist <= max(3.0 * p.tolerance_m, 1.5)):
                self.segment_start = target
                self.index += 1
                self.sigma = 0.0
                continue
            k = p.integral_gain
            hdg, e = los_heading(self.segment_start, target, pos, p.lookahead_m, k * self.sigma)
            if k > 0.0 and dt > 0.0:
                lam = p.lookahead_m
                self.sigma += dt * lam * e / (lam * lam + (e + k * self.sigma) ** 2)
                lim = p.integral_limit_m / k
                self.sigma = max(-lim, min(lim, self.sigma))
            err = angle_difference(hdg, yaw)
            is_last = self.index == len(self.waypoints) - 1
            v = speed_schedule(p, dist, err, is_last, speed_limit)
            return GuidanceOutput(hdg, v, e, dist, False)
        return None
