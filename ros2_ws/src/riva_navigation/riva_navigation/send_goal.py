"""Command-line tool to send a navigation goal (for demos and tests).

Examples
    ros2 run riva_navigation send_goal waypoints "10,0 20,10 30,0 20,-8 10,10"
    ros2 run riva_navigation send_goal coverage --spacing 2.5 --area "0,-10 24,-10 24,4 0,4"
    ros2 run riva_navigation send_goal home
    ros2 run riva_navigation send_goal cancel

UNVERIFIED IN ROS (not executed here).
"""
from __future__ import annotations

import argparse
import time

import rclpy
from geometry_msgs.msg import Point, Point32

from riva_interfaces.msg import NavigationGoal

TYPES = {"waypoints": NavigationGoal.TYPE_WAYPOINTS, "coverage": NavigationGoal.TYPE_COVERAGE,
         "home": NavigationGoal.TYPE_RETURN_HOME, "cancel": NavigationGoal.TYPE_CANCEL,
         "target": NavigationGoal.TYPE_TARGET_APPROACH}


def parse_points(text: str) -> list[tuple[float, float]]:
    pts = []
    for tok in text.split():
        x, y = tok.split(",")
        pts.append((float(x), float(y)))
    return pts


def main(args=None) -> None:
    ap = argparse.ArgumentParser(description="send a RIVA navigation goal")
    ap.add_argument("type", choices=list(TYPES))
    ap.add_argument("points", nargs="?", default="", help='"x1,y1 x2,y2 ..." in the map frame (m)')
    ap.add_argument("--area", default="", help="coverage polygon, same format")
    ap.add_argument("--spacing", type=float, default=0.0)
    ap.add_argument("--tolerance", type=float, default=0.0)
    ap.add_argument("--speed", type=float, default=0.0)
    ns = ap.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init(args=args)
    node = rclpy.create_node("riva_send_goal")
    pub = node.create_publisher(NavigationGoal, "/riva/navigation/goal", 10)
    msg = NavigationGoal()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.type = TYPES[ns.type]
    msg.waypoints = [Point(x=x, y=y, z=0.0) for x, y in parse_points(ns.points)]
    msg.area.points = [Point32(x=x, y=y, z=0.0) for x, y in parse_points(ns.area)]
    msg.lane_spacing_m, msg.tolerance_m, msg.speed_m_s = ns.spacing, ns.tolerance, ns.speed
    # wait briefly for the navigation node to connect, then publish once
    deadline = time.time() + 3.0
    while pub.get_subscription_count() == 0 and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        node.get_logger().warn("no navigation node connected to /riva/navigation/goal; publishing anyway")
    # matching is not always complete on both sides at the same instant: give discovery a moment
    end = time.time() + 1.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.3)
    node.get_logger().info(f"sent {ns.type} goal with {len(msg.waypoints)} waypoint(s)")
    node.destroy_node()
    rclpy.try_shutdown()
