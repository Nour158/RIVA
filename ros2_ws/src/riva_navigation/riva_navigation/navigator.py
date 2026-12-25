"""Navigation state machine for a differential-thrust surface vessel.

One ``Navigator.step()`` per cycle (10 Hz) turns the current pose estimate,
obstacle observations, vision target and safety flags into a guidance
command (desired heading + desired speed, or HOLD / IDLE) for riva_control.

Priority of behaviours in each step (highest first):
  1. MANUAL            manual control active -> pause, output IDLE
  2. LOCALIZATION_HOLD pose invalid -> stop, wait
  3. GEOFENCE_STOP     predicted boundary violation -> stop / steer inward
  4. obstacle          speed limit, HOLD_OBSTACLE, BLOCKED -> optional A* replan
  5. the active task   waypoints, coverage, target approach, return home

The vessel is never asked to move sideways or stop instantly: the output is
a heading and a forward speed; stopping means "propulsion neutral" and the
boat coasts, which is why the geofence and obstacle checks look ahead.
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field

from riva_common.angles import angle_difference, wrap_angle
from riva_common.geometry import Point
from riva_navigation.astar import OccupancyGrid, astar
from riva_navigation.coverage import lawnmower
from riva_navigation.geofence import Geofence, GeofenceParams
from riva_navigation.guidance import LosParams, WaypointManager
from riva_navigation.obstacles import ObstacleMonitor, ObstacleObservation, ObstacleParams
from riva_navigation.return_home import ReturnHomeParams, evaluate_return_home


class NavState(enum.IntEnum):
    """Matches riva_interfaces/NavigationStatus constants."""
    IDLE = 0
    NAVIGATING = 1
    COVERAGE = 2
    APPROACH_TARGET = 3
    TARGET_LOST = 4
    RETURN_HOME = 5
    HOLD_OBSTACLE = 6
    BLOCKED = 7
    GEOFENCE_STOP = 8
    MANUAL = 9
    LOCALIZATION_HOLD = 10
    COMPLETED = 11
    CANCELLED = 12
    REJECTED = 13


class GuidanceMode(enum.IntEnum):
    """Matches riva_interfaces/GuidanceCommand constants."""
    IDLE = 0
    HEADING = 1
    HOLD = 2


TASK_STATES = {NavState.NAVIGATING, NavState.COVERAGE, NavState.APPROACH_TARGET,
               NavState.TARGET_LOST, NavState.RETURN_HOME}


@dataclass
class NavPose:
    """The subset of the localization output navigation needs."""
    x: float
    y: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    valid: bool = True           # OK or DEGRADED
    ok: bool = True              # OK only
    position_std: float = 0.0


@dataclass
class TargetObservation:
    stamp: float
    bearing_rad: float           # relative to the bow, +left
    range_m: float = math.nan
    confidence: float = 1.0


@dataclass
class NavigatorParams:
    los: LosParams = field(default_factory=LosParams)
    geofence: GeofenceParams = field(default_factory=GeofenceParams)
    obstacles: ObstacleParams = field(default_factory=ObstacleParams)
    return_home: ReturnHomeParams = field(default_factory=ReturnHomeParams)
    degraded_speed_factor: float = 0.5
    coverage_spacing_m: float = 1.4       # <= swath at 30 deg wings (~1.5 m tip to tip): ESTIMATE
    coverage_margin_m: float = 2.0
    approach_speed_m_s: float = 0.2
    target_timeout_s: float = 1.0         # no detection this long -> TARGET_LOST
    target_search_s: float = 8.0          # then resume the suspended task
    target_capture_range_m: float = 0.8
    min_target_confidence: float = 0.5
    replan_on_blocked: bool = True
    max_replans: int = 2
    grid_resolution_m: float = 0.5
    keep_in_when_idle: bool = True        # steer back inside even after a task ends (current/wind drift)


@dataclass
class NavOutput:
    mode: GuidanceMode
    desired_heading: float
    desired_speed: float
    state: NavState
    waypoint_index: int = 0
    waypoint_count: int = 0
    distance_to_waypoint: float = math.nan
    cross_track_error: float = math.nan
    boundary_margin: float = math.nan
    nearest_obstacle: float = math.inf
    reason: str = ""


class Navigator:
    def __init__(self, geofence_polygon: list[Point], params: NavigatorParams | None = None) -> None:
        self.p = params or NavigatorParams()
        self.fence = Geofence(geofence_polygon, self.p.geofence)
        self.wps = WaypointManager(self.p.los)
        self.obst = ObstacleMonitor(self.p.obstacles, self.p.los.cruise_speed_m_s)
        self.bow_monitor = ObstacleMonitor(self.p.obstacles, self.p.los.cruise_speed_m_s)
        self.state = NavState.IDLE
        self.reason = ""
        self.home: Point | None = None
        self.task_state = NavState.IDLE       # task to resume after MANUAL / holds
        self.suspended: tuple[NavState, list[Point], int] | None = None
        self.target: TargetObservation | None = None
        self.lost_since: float | None = None
        self.replans = 0
        self.static_obstacles: list[tuple[Point, float]] = []
        self.last_pose: NavPose | None = None
        self.last_now: float | None = None

    # ----------------------------------------------------------- requests
    def set_home(self, p: Point) -> None:
        self.home = (float(p[0]), float(p[1]))

    def start_waypoints(self, waypoints: list[Point], start: Point) -> bool:
        bad = [w for w in waypoints if not self.fence.goal_allowed(w)]
        if not waypoints or bad:
            return self._reject(f"{len(bad)} waypoint(s) outside the geofence margin" if bad else "no waypoints")
        self.wps.load(waypoints, start)
        self._begin(NavState.NAVIGATING, f"{len(waypoints)} waypoints")
        return True

    def start_coverage(self, start: Point, area: list[Point] | None = None,
                       spacing_m: float | None = None, sweep_angle_rad: float = 0.0) -> bool:
        try:
            pts = lawnmower(area or self.fence.polygon, spacing_m or self.p.coverage_spacing_m,
                            sweep_angle_rad, max(self.p.coverage_margin_m, self.p.geofence.margin_m))
        except ValueError as exc:
            return self._reject(f"coverage plan failed: {exc}")
        if not all(self.fence.goal_allowed(w) for w in pts):
            return self._reject("coverage area extends beyond the geofence")
        self.wps.load(pts, start)
        self._begin(NavState.COVERAGE, f"lawn-mower with {len(pts)} waypoints")
        return True

    def approach_target(self) -> bool:
        if self.state in (NavState.NAVIGATING, NavState.COVERAGE):
            self.suspended = (self.state, list(self.wps.waypoints), self.wps.index)
        self._begin(NavState.APPROACH_TARGET, "approaching visual target")
        self.lost_since = None
        return True

    def request_return_home(self, pose: NavPose, propulsion_ok: bool, battery_wh: float) -> bool:
        if self.home is None:
            return self._reject("home position not set")
        dist = math.dist((pose.x, pose.y), self.home)
        d = evaluate_return_home(self.p.return_home, dist, pose.valid, pose.ok, pose.position_std,
                                 propulsion_ok, battery_wh)
        if not d.accepted:
            return self._reject(f"return-to-home rejected: {d.reason}")
        path = self._plan((pose.x, pose.y), self.home) or [self.home]
        self.wps.load(path, (pose.x, pose.y))
        self.suspended = None
        self._begin(NavState.RETURN_HOME, f"returning home ({dist:.1f} m, needs ~{d.energy_needed_wh:.0f} Wh)")
        return True

    def cancel(self, reason: str = "cancelled by request") -> None:
        self.wps.clear()
        self.suspended = None
        self.task_state = NavState.IDLE
        self.state, self.reason = NavState.CANCELLED, reason

    def update_target(self, obs: TargetObservation | None) -> None:
        if obs is not None and obs.confidence >= self.p.min_target_confidence \
                and math.isfinite(obs.bearing_rad):
            self.target = obs

    def add_static_obstacle(self, center: Point, radius_m: float) -> None:
        """Known obstacle in the map frame, used by A* replanning."""
        self.static_obstacles.append((center, radius_m))

    # ------------------------------------------------------------ helpers
    def _begin(self, state: NavState, reason: str) -> None:
        self.state = self.task_state = state
        self.reason = reason
        self.replans = 0
        self.obst.reset()

    def _reject(self, reason: str) -> bool:
        self.wps.clear()
        self.suspended = None
        self.state, self.task_state, self.reason = NavState.REJECTED, NavState.IDLE, reason
        return False

    def _hold(self, state: NavState, reason: str, **kw) -> NavOutput:
        self.state, self.reason = state, reason
        return NavOutput(GuidanceMode.HOLD, math.nan, 0.0, state, reason=reason, **kw)

    def _plan(self, start: Point, goal: Point) -> list[Point] | None:
        grid = OccupancyGrid.from_polygon(self.fence.polygon, self.p.grid_resolution_m)
        for c, r in self.static_obstacles:
            grid.add_disc(c, r)
        inflate = self.p.obstacles.half_beam_m + self.p.obstacles.clearance_m
        g = grid.inflated(inflate)
        path = astar(g, start, goal)
        return path[1:] if path else None

    # --------------------------------------------------------------- step
    def step(self, now: float, pose: NavPose, obstacles: list[ObstacleObservation] | None = None,
             manual_active: bool = False) -> NavOutput:
        self.last_pose = pose
        dt = 0.0 if self.last_now is None else max(0.0, min(now - self.last_now, 1.0))
        self.last_now = now
        pos = (pose.x, pose.y)
        if self.home is None and pose.valid:
            self.set_home(pos)
        kw = dict(waypoint_index=self.wps.index, waypoint_count=len(self.wps.waypoints))

        if manual_active:
            self.state, self.reason = NavState.MANUAL, "manual control active: autonomy paused"
            return NavOutput(GuidanceMode.IDLE, math.nan, 0.0, NavState.MANUAL, reason=self.reason, **kw)
        if self.task_state not in TASK_STATES:
            if self.p.keep_in_when_idle and pose.valid:
                fc = self.fence.check(pos, (pose.vx, pose.vy), pose.position_std)
                if fc.margin < self.p.geofence.margin_m * 0.5:
                    self.state = NavState.GEOFENCE_STOP
                    self.reason = f"drifting toward the boundary ({fc.margin:.1f} m): keep-in"
                    return NavOutput(GuidanceMode.HEADING, fc.recovery_heading,
                                     self.fence.recovery_speed(fc.margin), self.state, boundary_margin=fc.margin,
                                     reason=self.reason, **kw)
                if self.state == NavState.GEOFENCE_STOP:
                    self.state, self.reason = NavState.IDLE, "back inside the keep-in margin"
            st = self.state if self.state in (NavState.COMPLETED, NavState.CANCELLED, NavState.REJECTED) \
                else NavState.IDLE
            self.state = st
            return NavOutput(GuidanceMode.IDLE, math.nan, 0.0, st, reason=self.reason, **kw)
        if not pose.valid:
            return self._hold(NavState.LOCALIZATION_HOLD, "localization not valid: holding", **kw)

        # --- geofence
        fc = self.fence.check(pos, (pose.vx, pose.vy), pose.position_std)
        kw["boundary_margin"] = fc.margin
        if not fc.inside:
            self.state, self.reason = NavState.GEOFENCE_STOP, f"outside geofence by {-fc.margin:.1f} m: recovering"
            return NavOutput(GuidanceMode.HEADING, fc.recovery_heading, self.fence.recovery_speed(fc.margin),
                             NavState.GEOFENCE_STOP, reason=self.reason, **kw)

        speed_limit = math.inf
        if not pose.ok:
            speed_limit = self.p.los.cruise_speed_m_s * self.p.degraded_speed_factor

        # --- task guidance (before obstacle checks, so the check can look along the DESIRED course)
        if self.task_state in (NavState.APPROACH_TARGET, NavState.TARGET_LOST):
            out = self._target_step(now, pose, speed_limit, kw)
        else:
            g = self.wps.step(pos, pose.yaw, speed_limit, dt)
            if g is None:
                done = "home reached" if self.task_state == NavState.RETURN_HOME else "all waypoints reached"
                self.task_state = NavState.IDLE
                return self._hold(NavState.COMPLETED, done, waypoint_index=self.wps.index,
                                  waypoint_count=len(self.wps.waypoints))
            kw.update(waypoint_index=self.wps.index, distance_to_waypoint=g.distance_to_waypoint,
                      cross_track_error=g.cross_track_error)
            self.state = self.task_state
            self.reason = f"to waypoint {self.wps.index + 1}/{len(self.wps.waypoints)}"
            out = NavOutput(GuidanceMode.HEADING, g.desired_heading, g.desired_speed, self.state,
                            reason=self.reason, **kw)
        if out.mode != GuidanceMode.HEADING:
            return out

        # --- obstacles: corridor along the desired course decides; the bow corridor only slows
        obs = obstacles or []
        turn = angle_difference(out.desired_heading, pose.yaw)
        along_desired = [ObstacleObservation(o.range_m, o.bearing_rad - turn, o.radius_m) for o in obs]
        assess = self.obst.assess(along_desired, now)
        bow = self.bow_monitor.assess(obs, now)
        out.nearest_obstacle = min(assess.nearest_in_corridor_m, bow.nearest_in_corridor_m)
        if assess.blocked:
            if self.p.replan_on_blocked and self.replans < self.p.max_replans and self.wps.active:
                self._add_observed_obstacles(pose, obs)
                goal = self.wps.waypoints[-1] if self.task_state == NavState.RETURN_HOME else self.wps.current
                path = self._plan(pos, goal)
                if path:
                    remaining = self.wps.waypoints[self.wps.index + 1:]
                    self.wps.load(path + remaining, pos)
                    self.replans += 1
                    self.obst.reset()
                    self.state, self.reason = self.task_state, f"replanned around obstacle (A*, {len(path)} legs)"
                    return NavOutput(GuidanceMode.HOLD, math.nan, 0.0, self.state, reason=self.reason, **kw)
                return self._hold(NavState.BLOCKED, "path blocked and no A* route found", **kw)
            return self._hold(NavState.BLOCKED, "path blocked", **kw)
        if assess.stop:
            return self._hold(NavState.HOLD_OBSTACLE, f"obstacle {assess.nearest_in_corridor_m:.1f} m ahead "
                                                      f"on the desired course", **kw)
        out.desired_speed = min(out.desired_speed, assess.speed_limit_m_s)
        if bow.stop:
            # desired course is clear but the bow still points at the obstacle: turn slowly
            out.desired_speed = min(out.desired_speed, self.p.los.min_speed_m_s)

        # --- geofence: never command a heading that leaves when a violation is predicted
        if fc.predicted_violation and out.mode == GuidanceMode.HEADING and \
                not self.fence.heading_points_inward(pos, out.desired_heading):
            return self._hold(NavState.GEOFENCE_STOP, "boundary ahead: stopping", **kw)
        return out

    def _target_step(self, now: float, pose: NavPose, speed_limit: float, kw: dict) -> NavOutput:
        t = self.target
        fresh = t is not None and now - t.stamp <= self.p.target_timeout_s
        if fresh:
            self.lost_since = None
            if math.isfinite(t.range_m) and t.range_m <= self.p.target_capture_range_m:
                self.task_state = NavState.IDLE
                return self._hold(NavState.COMPLETED, "target within capture range", **kw)
            self.task_state = self.state = NavState.APPROACH_TARGET
            self.reason = "approaching visual target"
            hdg = wrap_angle(pose.yaw + t.bearing_rad)
            return NavOutput(GuidanceMode.HEADING, hdg, min(self.p.approach_speed_m_s, speed_limit),
                             self.state, reason=self.reason, **kw)
        if self.lost_since is None:
            self.lost_since = now
        self.task_state = self.state = NavState.TARGET_LOST
        if now - self.lost_since > self.p.target_search_s:
            if self.suspended:
                st, pts, idx = self.suspended
                self.suspended = None
                self.wps.load(pts, (pose.x, pose.y))
                self.wps.index = idx
                self._begin(st, "target lost: resuming previous task")
            else:
                self.task_state = NavState.IDLE
                return self._hold(NavState.COMPLETED, "target lost: no task to resume", **kw)
            return NavOutput(GuidanceMode.HOLD, math.nan, 0.0, self.state, reason=self.reason, **kw)
        self.reason = f"target lost {now - self.lost_since:.1f} s: holding course slowly"
        return NavOutput(GuidanceMode.HEADING, pose.yaw, min(self.p.los.min_speed_m_s, speed_limit),
                         self.state, reason=self.reason, **kw)

    def _add_observed_obstacles(self, pose: NavPose, obstacles: list[ObstacleObservation]) -> None:
        for o in obstacles:
            if math.isfinite(o.range_m) and math.isfinite(o.bearing_rad):
                ang = pose.yaw + o.bearing_rad
                c = (pose.x + o.range_m * math.cos(ang), pose.y + o.range_m * math.sin(ang))
                if all(math.dist(c, s[0]) > 0.5 for s in self.static_obstacles):
                    self.static_obstacles.append((c, o.radius_m))
