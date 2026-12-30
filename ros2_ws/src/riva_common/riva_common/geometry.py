"""Planar geometry used by navigation (geofence, coverage) and evaluation.

All coordinates are metres in the local ENU ``map`` frame: x = east, y = north.
Polygons are sequences of (x, y) vertices, open (the last vertex is not
repeated) and simple (edges do not cross).
"""
from __future__ import annotations

import math
from typing import Iterable, Sequence

Point = tuple[float, float]
Polygon = Sequence[Point]


def validate_polygon(polygon: Polygon) -> list[Point]:
    """Return the polygon as a list of float tuples, or raise ValueError."""
    pts = [(float(x), float(y)) for x, y in polygon]
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3:
        raise ValueError("a polygon needs at least 3 distinct vertices")
    if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in pts):
        raise ValueError("polygon vertices must be finite")
    if abs(polygon_area(pts)) < 1e-9:
        raise ValueError("polygon has zero area")
    return pts


def polygon_area(polygon: Polygon) -> float:
    """Signed area (positive when vertices run counter-clockwise)."""
    area = 0.0
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return 0.5 * area


def polygon_centroid(polygon: Polygon) -> Point:
    """Area centroid of a simple polygon."""
    a = polygon_area(polygon)
    cx = cy = 0.0
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        cross = x1 * y2 - x2 * y1
        cx += (x1 + x2) * cross
        cy += (y1 + y2) * cross
    return (cx / (6.0 * a), cy / (6.0 * a))


def point_in_polygon(point: Point, polygon: Polygon) -> bool:
    """Even-odd ray-casting test. Points exactly on an edge count as inside."""
    px, py = point
    n = len(polygon)
    if distance_to_polygon_boundary(point, polygon) < 1e-9:
        return True
    inside = False
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > py) != (y2 > py):
            x_cross = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < x_cross:
                inside = not inside
    return inside


def distance_point_segment(p: Point, a: Point, b: Point) -> float:
    """Euclidean distance from point p to segment ab."""
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    seg2 = dx * dx + dy * dy
    if seg2 < 1e-18:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def distance_to_polygon_boundary(point: Point, polygon: Polygon) -> float:
    """Unsigned distance from a point to the nearest polygon edge."""
    n = len(polygon)
    return min(distance_point_segment(point, polygon[i], polygon[(i + 1) % n]) for i in range(n))


def signed_distance_inside(point: Point, polygon: Polygon) -> float:
    """Distance to the boundary, positive inside the polygon, negative outside."""
    d = distance_to_polygon_boundary(point, polygon)
    return d if point_in_polygon(point, polygon) else -d


def rotate(point: Point, angle: float, origin: Point = (0.0, 0.0)) -> Point:
    """Rotate ``point`` counter-clockwise by ``angle`` (rad) about ``origin``."""
    ox, oy = origin
    x, y = point[0] - ox, point[1] - oy
    c, s = math.cos(angle), math.sin(angle)
    return (ox + c * x - s * y, oy + s * x + c * y)


def path_length(points: Iterable[Point]) -> float:
    """Total length of a polyline."""
    pts = list(points)
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
