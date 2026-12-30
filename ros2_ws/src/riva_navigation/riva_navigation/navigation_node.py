"""ROS 2 wrapper for the Navigator (P2).

Subscribes  /riva/localization/pose (nav_msgs/Odometry), /riva/localization/status,
            /riva/navigation/goal (riva_interfaces/NavigationGoal),
            /riva/vision/target, /riva/perception/obstacles, /riva/safety/status,
            /riva/actuators/status, /riva/battery (sensor_msgs/BatteryState)
Publishes   /riva/navigation/guidance (riva_interfaces/GuidanceCommand, 10 Hz)
            /riva/navigation/status   (riva_interfaces/NavigationStatus, 10 Hz)
            /riva/navigation/plan     (nav_msgs/Path: active waypoint list)
            /riva/navigation/markers  (visualization_msgs/MarkerArray: geofence, waypoints)

UNVERIFIED IN ROS: the Navigator core is unit- and simulation-tested; this
wrapper was not run (no ROS installation in the design environment).
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Point as PointMsg
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from visualization_msgs.msg import Marker, MarkerArray

from riva_common.angles import yaw_from_quaternion
from riva_common.ros_params import declare_dataclass, stamp_to_sec
from riva_interfaces.msg import (ActuatorStatus, GuidanceCommand, LocalizationStatus, NavigationGoal,
                                 NavigationStatus, ObstacleArray, SafetyStatus, VisionTarget)
from riva_navigation.navigator import GuidanceMode, Navigator, NavigatorParams, NavPose, TargetObservation
from riva_navigation.obstacles import ObstacleObservation


class NavigationNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_navigation")
        self.params = declare_dataclass(self, "navigator", NavigatorParams())
        flat = self.declare_parameter("geofence", [-5.0, -15.0, 40.0, -15.0, 40.0, 20.0, -5.0, 20.0]).value
        if len(flat) < 6 or len(flat) % 2:
            raise ValueError("geofence must be a flat list x1,y1,x2,y2,... with at least 3 points")
        self.fence = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.battery_capacity_wh = self.declare_parameter("battery_capacity_wh", 348.0).value
        self.pose_timeout = self.declare_parameter("pose_timeout_s", 0.5).value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.nav = Navigator(self.fence, self.params)
        self.pose: NavPose | None = None
        self.pending_goal: NavigationGoal | None = None
        self.pose_stamp = -math.inf
        self.loc_state = LocalizationStatus.STATE_INITIALIZING
        self.pos_std = math.inf
        self.manual = False
        self.propulsion_ok = True
        self.battery_wh = math.nan
        self.obstacles: list[ObstacleObservation] = []
        self.obstacle_stamp = -math.inf

        self.create_subscription(Odometry, "/riva/localization/pose", self.on_pose, 10)
        self.create_subscription(LocalizationStatus, "/riva/localization/status", self.on_loc_status, 10)
        self.create_subscription(NavigationGoal, "/riva/navigation/goal", self.on_goal, 10)
        self.create_subscription(VisionTarget, "/riva/vision/target", self.on_target, 10)
        self.create_subscription(ObstacleArray, "/riva/perception/obstacles", self.on_obstacles, 10)
        self.create_subscription(SafetyStatus, "/riva/safety/status", self.on_safety, 10)
        self.create_subscription(ActuatorStatus, "/riva/actuators/status", self.on_act, 10)
        self.create_subscription(BatteryState, "/riva/battery", self.on_battery, 10)
        self.pub_guid = self.create_publisher(GuidanceCommand, "/riva/navigation/guidance", 10)
        self.pub_status = self.create_publisher(NavigationStatus, "/riva/navigation/status", 10)
        self.pub_plan = self.create_publisher(Path, "/riva/navigation/plan", 1)
        self.pub_markers = self.create_publisher(MarkerArray, "/riva/navigation/markers", 1)
        self.create_timer(0.1, self.on_timer)
        self.create_timer(2.0, self.publish_markers)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------- inputs
    def on_pose(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = msg.twist.twist.linear.x, msg.twist.twist.linear.y
        vel_ok = msg.twist.covariance[0] < 1e5
        self.pose = NavPose(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                            (c * u - s * v) if vel_ok else 0.0, (s * u + c * v) if vel_ok else 0.0,
                            True, True, self.pos_std)
        self.pose_stamp = self.now_s()
        if self.pending_goal is not None:
            self._apply_goal(self.pending_goal)

    def on_loc_status(self, msg: LocalizationStatus) -> None:
        self.loc_state = msg.state
        self.pos_std = msg.position_std_m

    def on_goal(self, msg: NavigationGoal) -> None:
        if msg.header.frame_id not in ("", self.map_frame):
            self.get_logger().error(f"goal in frame '{msg.header.frame_id}' rejected: use '{self.map_frame}'")
            return
        if self.pose is None:
            # localization not ready yet (start-up): keep the latest goal and apply it on the first pose
            self.pending_goal = msg
            self.get_logger().warn("goal received before the first pose: queued until localization is ready")
            return
        self._apply_goal(msg)

    def _apply_goal(self, msg: NavigationGoal) -> None:
        self.pending_goal = None
        start = (self.pose.x, self.pose.y)
        pts = [(p.x, p.y) for p in msg.waypoints]
        if msg.tolerance_m > 0:
            self.nav.p.los.tolerance_m = msg.tolerance_m
        if msg.speed_m_s > 0:
            self.nav.p.los.cruise_speed_m_s = msg.speed_m_s
        if msg.type == NavigationGoal.TYPE_WAYPOINTS:
            self.nav.start_waypoints(pts, start)
        elif msg.type == NavigationGoal.TYPE_COVERAGE:
            area = [(p.x, p.y) for p in msg.area.points] or None
            self.nav.start_coverage(start, area, msg.lane_spacing_m or None)
        elif msg.type == NavigationGoal.TYPE_RETURN_HOME:
            self.nav.request_return_home(self._pose_now(), self.propulsion_ok, self.battery_wh)
        elif msg.type == NavigationGoal.TYPE_TARGET_APPROACH:
            self.nav.approach_target()
        elif msg.type == NavigationGoal.TYPE_CANCEL:
            self.nav.cancel()
        self.get_logger().info(f"goal type {msg.type}: {self.nav.state.name} - {self.nav.reason}")
        self.publish_plan()

    def on_target(self, msg: VisionTarget) -> None:
        if msg.detected:
            self.nav.update_target(TargetObservation(stamp_to_sec(msg.header.stamp), msg.bearing_rad,
                                                     msg.range_m, msg.confidence))

    def on_obstacles(self, msg: ObstacleArray) -> None:
        self.obstacles = [ObstacleObservation(o.range_m, o.bearing_rad, o.radius_m) for o in msg.obstacles]
        self.obstacle_stamp = self.now_s()

    def on_safety(self, msg: SafetyStatus) -> None:
        self.manual = msg.manual_active

    def on_act(self, msg: ActuatorStatus) -> None:
        self.propulsion_ok = msg.propulsion_ok and not msg.hardware_estop

    def on_battery(self, msg: BatteryState) -> None:
        if math.isfinite(msg.percentage) and msg.percentage >= 0:
            self.battery_wh = msg.percentage * self.battery_capacity_wh

    def _pose_now(self) -> NavPose:
        p = self.pose
        fresh = p is not None and self.now_s() - self.pose_stamp <= self.pose_timeout
        valid = fresh and self.loc_state in (LocalizationStatus.STATE_OK, LocalizationStatus.STATE_DEGRADED)
        ok = fresh and self.loc_state == LocalizationStatus.STATE_OK
        if p is None:
            return NavPose(0.0, 0.0, 0.0, valid=False, ok=False, position_std=math.inf)
        return NavPose(p.x, p.y, p.yaw, p.vx, p.vy, valid, ok, self.pos_std)

    # -------------------------------------------------------------- output
    def on_timer(self) -> None:
        now = self.now_s()
        obstacles = self.obstacles if now - self.obstacle_stamp < 1.0 else []
        prev_n = len(self.nav.wps.waypoints)
        out = self.nav.step(now, self._pose_now(), obstacles, self.manual)
        stamp = self.get_clock().now().to_msg()
        g = GuidanceCommand()
        g.header.stamp = stamp
        g.header.frame_id = self.map_frame
        g.mode = int(out.mode)
        g.desired_heading_rad = float(out.desired_heading) if out.mode == GuidanceMode.HEADING else 0.0
        g.desired_speed_m_s = float(out.desired_speed)
        g.reason = out.reason
        self.pub_guid.publish(g)
        s = NavigationStatus()
        s.header = g.header
        s.state = int(out.state)
        s.waypoint_index, s.waypoint_count = out.waypoint_index, out.waypoint_count
        s.distance_to_waypoint_m = float(out.distance_to_waypoint)
        s.cross_track_error_m = float(out.cross_track_error)
        s.desired_heading_rad = g.desired_heading_rad
        s.desired_speed_m_s = g.desired_speed_m_s
        s.boundary_margin_m = float(out.boundary_margin)
        s.nearest_obstacle_m = float(out.nearest_obstacle)
        s.reason = out.reason
        self.pub_status.publish(s)
        if len(self.nav.wps.waypoints) != prev_n:
            self.publish_plan()

    def publish_plan(self) -> None:
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.nav.wps.waypoints:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_plan.publish(path)

    def publish_markers(self) -> None:
        ma = MarkerArray()
        fence = Marker()
        fence.header.frame_id = self.map_frame
        fence.ns, fence.id, fence.type, fence.action = "geofence", 0, Marker.LINE_STRIP, Marker.ADD
        fence.scale.x = 0.15
        fence.color.r, fence.color.a = 1.0, 1.0
        fence.pose.orientation.w = 1.0
        for x, y in self.fence + [self.fence[0]]:
            fence.points.append(PointMsg(x=x, y=y, z=0.0))
        ma.markers.append(fence)
        wps = Marker()
        wps.header.frame_id = self.map_frame
        wps.ns, wps.id, wps.type, wps.action = "waypoints", 1, Marker.SPHERE_LIST, Marker.ADD
        wps.scale.x = wps.scale.y = wps.scale.z = 0.6
        wps.color.g, wps.color.b, wps.color.a = 0.8, 1.0, 1.0
        wps.pose.orientation.w = 1.0
        for x, y in self.nav.wps.waypoints:
            wps.points.append(PointMsg(x=x, y=y, z=0.0))
        ma.markers.append(wps)
        self.pub_markers.publish(ma)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
