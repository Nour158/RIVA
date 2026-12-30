"""Operating-area boundary (geofence).

Three layers, from planning to execution:
  1. Goals and coverage plans are rejected if any waypoint is outside the
     fence shrunk by ``margin_m``.
  2. While moving, the position predicted ``lookahead_s`` ahead (including the
     position uncertainty) is checked. If it would cross the boundary the
     navigator stops propulsion (GEOFENCE_STOP) and only accepts headings
     that point back inside.
  3. If the vessel is already outside (pushed by current or wind), it steers
     toward the polygon centroid at low speed and reports a violation.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from riva_common.geometry import (Point, polygon_centroid, signed_distance_inside,
                                  validate_polygon)


@dataclass
class GeofenceParams:
    margin_m: float = 2.0         # keep-in distance from the bank/boundary
    lookahead_s: float = 4.0      # stopping time at 0.4 m/s is several seconds (no brakes)
    recovery_speed_m_s: float = 0.2
    recovery_gain_m_s_per_m: float = 0.25  # add speed as the margin shrinks (speed is open loop)
    recovery_max_speed_m_s: float = 0.45   # escalate up to about cruise to beat a current


@dataclass
class GeofenceCheck:
    inside: bool                  # current position inside the fence (no margin)
    margin: float                 # signed distance to the boundary (m)
    predicted_violation: bool     # predicted position within margin of / beyond the boundary
    recovery_heading: float       # heading toward the interior


class Geofence:
    def __init__(self, polygon: list[Point], params: GeofenceParams | None = None) -> None:
        self.polygon = validate_polygon(polygon)
        self.p = params or GeofenceParams()
        self.centroid = polygon_centroid(self.polygon)

    def goal_allowed(self, point: Point) -> bool:
        return signed_distance_inside(point, self.polygon) >= self.p.margin_m

    def check(self, pos: Point, vel: Point, position_std: float = 0.0) -> GeofenceCheck:
        margin = signed_distance_inside(pos, self.polygon)
        pred = (pos[0] + vel[0] * self.p.lookahead_s, pos[1] + vel[1] * self.p.lookahead_s)
        pred_margin = signed_distance_inside(pred, self.polygon) - position_std
        rec = math.atan2(self.centroid[1] - pos[1], self.centroid[0] - pos[0])
        # only flag when the prediction is ALSO moving outward (avoid stopping when heading back in)
        moving_out = pred_margin < margin - 1e-3
        violation = pred_margin < self.p.margin_m * 0.5 and (moving_out or margin < self.p.margin_m * 0.5)
        return GeofenceCheck(margin >= 0.0, margin, violation, rec)

    def recovery_speed(self, margin_m: float) -> float:
        """Speed to command while steering back inside.

        Speed control is open loop (no credible speed-over-water measurement), so a
        fixed slow speed may not overcome a current. The request therefore grows as
        the margin shrinks, up to ``recovery_max_speed_m_s``.
        """
        deficit = max(0.0, self.p.margin_m - margin_m)
        return min(self.p.recovery_max_speed_m_s,
                   self.p.recovery_speed_m_s + self.p.recovery_gain_m_s_per_m * deficit)

    def heading_points_inward(self, pos: Point, heading: float, probe_m: float = 1.0) -> bool:
        """True when moving ``probe_m`` along ``heading`` increases the distance to the boundary."""
        here = signed_distance_inside(pos, self.polygon)
        ahead = (pos[0] + probe_m * math.cos(heading), pos[1] + probe_m * math.sin(heading))
        return signed_distance_inside(ahead, self.polygon) > here
