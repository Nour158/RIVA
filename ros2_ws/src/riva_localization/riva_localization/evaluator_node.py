"""Compares the localization estimate with simulator ground truth (evaluation only).

Ground truth is read from /riva/sim/ground_truth/odom (lite simulator, or the
Gazebo OdometryPublisher remapped in riva_bringup). It is NEVER fed back into
the localizer: this node only measures error.

Publishes /riva/localization/eval (std_msgs/Float64MultiArray:
[position_error_m, heading_error_rad, position_rmse_m, heading_rmse_rad])
and writes a CSV on shutdown if ``csv_path`` is set.

UNVERIFIED IN ROS (not executed here).
"""
from __future__ import annotations

import csv
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from riva_common.angles import wrap_angle, yaw_from_quaternion
from riva_common.ros_params import stamp_to_sec


class EvaluatorNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_localization_evaluator")
        self.csv_path = self.declare_parameter("csv_path", "").value
        self.truth: Odometry | None = None
        self.rows: list[tuple[float, float, float]] = []
        self.create_subscription(Odometry, "/riva/sim/ground_truth/odom", self.on_truth, 10)
        self.create_subscription(Odometry, "/riva/localization/pose", self.on_est, 10)
        self.pub = self.create_publisher(Float64MultiArray, "/riva/localization/eval", 10)

    def on_truth(self, msg: Odometry) -> None:
        self.truth = msg

    def on_est(self, msg: Odometry) -> None:
        if self.truth is None:
            return
        tp, ep = self.truth.pose.pose, msg.pose.pose
        pe = math.hypot(tp.position.x - ep.position.x, tp.position.y - ep.position.y)
        he = wrap_angle(yaw_from_quaternion(ep.orientation.x, ep.orientation.y, ep.orientation.z, ep.orientation.w)
                        - yaw_from_quaternion(tp.orientation.x, tp.orientation.y, tp.orientation.z, tp.orientation.w))
        self.rows.append((stamp_to_sec(msg.header.stamp), pe, he))
        n = len(self.rows)
        prmse = math.sqrt(sum(r[1] ** 2 for r in self.rows) / n)
        hrmse = math.sqrt(sum(r[2] ** 2 for r in self.rows) / n)
        self.pub.publish(Float64MultiArray(data=[pe, he, prmse, hrmse]))
        if n % 200 == 0:
            self.get_logger().info(f"position RMSE {prmse:.2f} m, heading RMSE {math.degrees(hrmse):.1f} deg (n={n})")

    def save(self) -> None:
        if self.csv_path and self.rows:
            with open(self.csv_path, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["t", "position_error_m", "heading_error_rad"])
                w.writerows(self.rows)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EvaluatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()
