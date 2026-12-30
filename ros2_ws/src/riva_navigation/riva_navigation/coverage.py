"""Lawn-mower (boustrophedon) coverage over a polygon.

The polygon is rotated so the sweep direction is horizontal, horizontal
scan lines spaced ``spacing_m`` apart are intersected with the polygon
shrunk by ``margin_m``, and the segments are joined in alternating
directions. Works for convex polygons and for simple concave polygons as
long as each scan line crosses the shrunk area in one interval; extra
intervals on a scan line are visited in order, which may cross a concave
notch, so every generated leg is checked against the polygon and the
plan is rejected if any leg leaves it.
"""
from __future__ import annotations


from riva_common.geometry import (Point, distance_to_polygon_boundary, point_in_polygon, rotate,
                                  validate_polygon)


def _scanline_intervals(poly: list[Point], y: float) -> list[tuple[float, float]]:
    xs = []
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
    xs.sort()
    return [(xs[i], xs[i + 1]) for i in range(0, len(xs) - 1, 2)]


def _segment_inside(a: Point, b: Point, poly: list[Point], margin: float, samples: int = 20) -> bool:
    for k in range(samples + 1):
        t = k / samples
        p = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not point_in_polygon(p, poly) or distance_to_polygon_boundary(p, poly) < margin - 1e-6:
            return False
    return True


def lawnmower(polygon: list[Point], spacing_m: float, sweep_angle_rad: float = 0.0,
              margin_m: float = 1.0) -> list[Point]:
    """Return coverage waypoints (map frame) for ``polygon``.

    ``spacing_m`` should not exceed the swath the robot actually collects
    (wing span at the working angle), otherwise strips are missed.
    """
    if spacing_m <= 0.0:
        raise ValueError("spacing must be positive")
    if margin_m < 0.0:
        raise ValueError("margin must be non-negative")
    poly = validate_polygon(polygon)
    rot = [rotate(p, -sweep_angle_rad) for p in poly]
    ys = [p[1] for p in rot]
    y = min(ys) + margin_m
    y_max = max(ys) - margin_m
    legs: list[tuple[Point, Point]] = []
    flip = False
    while y <= y_max + 1e-9:
        for x0, x1 in _scanline_intervals(rot, y):
            a, b = (x0, y), (x1, y)
            # pull the ends inside by the margin, measured along the line
            for _ in range(60):
                if distance_to_polygon_boundary(a, rot) >= margin_m or a[0] >= b[0]:
                    break
                a = (a[0] + margin_m / 20.0, y)
            for _ in range(60):
                if distance_to_polygon_boundary(b, rot) >= margin_m or b[0] <= a[0]:
                    break
                b = (b[0] - margin_m / 20.0, y)
            if b[0] - a[0] > 1e-3:
                legs.append((b, a) if flip else (a, b))
        flip = not flip
        y += spacing_m
    if not legs:
        raise ValueError("area too small for the requested spacing and margin")
    waypoints: list[Point] = []
    for a, b in legs:
        waypoints.extend([a, b])
    out = [rotate(p, sweep_angle_rad) for p in waypoints]
    for i in range(len(out) - 1):
        if not _segment_inside(out[i], out[i + 1], poly, margin_m * 0.5):
            raise ValueError("coverage leg leaves the area (concave polygon); split the area")
    return out
