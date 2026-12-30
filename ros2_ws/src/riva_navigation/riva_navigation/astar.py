"""A* path planning on a 2-D occupancy grid (Priority 1 capability).

The grid covers the operating area in the map frame. Obstacles and cells
outside the geofence are occupied; occupancy is inflated by the vessel
half-width plus clearance so the planned path keeps the hull clear.
Moves are 8-connected without cutting corners past occupied cells; the
heuristic is the octile distance, which is admissible for these moves.
The raw cell path is shortened by line-of-sight pruning, which also
suits a boat that cannot follow sharp zig-zags.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

from riva_common.geometry import Point, point_in_polygon

SQRT2 = math.sqrt(2.0)


@dataclass
class OccupancyGrid:
    origin: Point                 # map coordinates of cell (0, 0) lower-left corner
    resolution_m: float
    occupied: np.ndarray          # bool [rows=y, cols=x]

    @classmethod
    def from_polygon(cls, polygon: list[Point], resolution_m: float) -> "OccupancyGrid":
        xs = [p[0] for p in polygon]
        ys = [p[1] for p in polygon]
        x0, y0 = min(xs), min(ys)
        nx = int(math.ceil((max(xs) - x0) / resolution_m))
        ny = int(math.ceil((max(ys) - y0) / resolution_m))
        occ = np.zeros((ny, nx), dtype=bool)
        for r in range(ny):
            for c in range(nx):
                center = (x0 + (c + 0.5) * resolution_m, y0 + (r + 0.5) * resolution_m)
                occ[r, c] = not point_in_polygon(center, polygon)
        return cls((x0, y0), resolution_m, occ)

    def to_cell(self, p: Point) -> tuple[int, int]:
        return (int((p[1] - self.origin[1]) / self.resolution_m),
                int((p[0] - self.origin[0]) / self.resolution_m))

    def to_point(self, cell: tuple[int, int]) -> Point:
        r, c = cell
        return (self.origin[0] + (c + 0.5) * self.resolution_m,
                self.origin[1] + (r + 0.5) * self.resolution_m)

    def in_bounds(self, cell: tuple[int, int]) -> bool:
        return 0 <= cell[0] < self.occupied.shape[0] and 0 <= cell[1] < self.occupied.shape[1]

    def add_disc(self, center: Point, radius_m: float) -> None:
        r0, c0 = self.to_cell(center)
        k = int(math.ceil(radius_m / self.resolution_m)) + 1
        for r in range(r0 - k, r0 + k + 1):
            for c in range(c0 - k, c0 + k + 1):
                if self.in_bounds((r, c)) and math.dist(self.to_point((r, c)), center) <= radius_m:
                    self.occupied[r, c] = True

    def inflated(self, radius_m: float) -> "OccupancyGrid":
        k = int(math.ceil(radius_m / self.resolution_m))
        occ = self.occupied
        out = occ.copy()
        rows, cols = np.nonzero(occ)
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                if dr * dr + dc * dc > k * k:
                    continue
                rr, cc = rows + dr, cols + dc
                ok = (rr >= 0) & (rr < occ.shape[0]) & (cc >= 0) & (cc < occ.shape[1])
                out[rr[ok], cc[ok]] = True
        return OccupancyGrid(self.origin, self.resolution_m, out)


def astar(grid: OccupancyGrid, start: Point, goal: Point) -> list[Point] | None:
    """Shortest 8-connected path from start to goal, or None if none exists."""
    s, g = grid.to_cell(start), grid.to_cell(goal)
    if not (grid.in_bounds(s) and grid.in_bounds(g)) or grid.occupied[g]:
        return None
    occ = grid.occupied

    def h(a: tuple[int, int]) -> float:
        dr, dc = abs(a[0] - g[0]), abs(a[1] - g[1])
        return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)

    open_heap = [(h(s), 0.0, s)]
    came: dict[tuple[int, int], tuple[int, int]] = {}
    cost = {s: 0.0}
    closed: set[tuple[int, int]] = set()
    while open_heap:
        _, gc, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        if cur == g:
            cells = [cur]
            while cur in came:
                cur = came[cur]
                cells.append(cur)
            cells.reverse()
            pts = [grid.to_point(c) for c in cells]
            pts[0], pts[-1] = start, goal
            return prune_line_of_sight(grid, pts)
        closed.add(cur)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nb = (cur[0] + dr, cur[1] + dc)
                if not grid.in_bounds(nb) or (occ[nb] and nb != s):
                    continue
                if dr and dc and (occ[cur[0] + dr, cur[1]] or occ[cur[0], cur[1] + dc]):
                    continue  # no corner cutting
                ng = gc + (SQRT2 if dr and dc else 1.0)
                if ng < cost.get(nb, math.inf):
                    cost[nb] = ng
                    came[nb] = cur
                    heapq.heappush(open_heap, (ng + h(nb), ng, nb))
    return None


def line_free(grid: OccupancyGrid, a: Point, b: Point) -> bool:
    n = max(2, int(math.dist(a, b) / (grid.resolution_m * 0.5)))
    for k in range(n + 1):
        t = k / n
        cell = grid.to_cell((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        if not grid.in_bounds(cell) or grid.occupied[cell]:
            return False
    return True


def prune_line_of_sight(grid: OccupancyGrid, pts: list[Point]) -> list[Point]:
    """Keep only the waypoints needed so every leg stays in free space."""
    if len(pts) <= 2:
        return pts
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not line_free(grid, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out
