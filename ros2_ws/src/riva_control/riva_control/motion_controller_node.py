"""ROS 2 wrapper for the MotionController (P3).

Subscribes  /riva/navigation/guidance (riva_interfaces/GuidanceCommand) -> HEADING / HOLD / IDLE
            /riva/cmd_vel (geometry_msgs/Twist: linear.x m/s, angular.z rad/s) -> RATE mode
            /riva/localization/pose (yaw), /imu/data (gyro z)
Publishes   /riva/control/motor_request (riva_interfaces/MotorRequest, 20 Hz)
            /diagnostics (diagnostic_msgs/DiagnosticArray, 2 Hz)

This node NEVER drives actuators; the safety arbiter decides what reaches them.

UNVERIFIED IN ROS (core tested; wrapper not executed here).
"""
from __future__ import annotations

import math

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from riva_common.angles import yaw_from_quaternion
from riva_common.ros_params import declare_dataclass
from riva_control.motion_controller import ControlInput, ControlMode, ControllerParams, MotionController
from riva_interfaces.msg import GuidanceCommand, MotorRequest


class MotionControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_motion_controller")
        self.params = declare_dataclass(self, "controller", ControllerParams())
        self.accept_cmd_vel = self.declare_parameter("accept_cmd_vel", True).value
        self.ctrl = MotionController(self.params)
        self.create_subscription(GuidanceCommand, "/riva/navigation/guidance", self.on_guidance, 10)
        self.create_subscription(Twist, "/riva/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Odometry, "/riva/localization/pose", self.on_pose, 10)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.pub = self.create_publisher(MotorRequest, "/riva/control/motor_request", 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.last = None
        self.create_timer(0.05, self.on_timer)
        self.create_timer(0.5, self.on_diag)
        self.get_logger().warn("heading PID gains are SIMULATION gains: re-tune on the water")

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_guidance(self, msg: GuidanceCommand) -> None:
        mode = {GuidanceCommand.MODE_HEADING: ControlMode.HEADING, GuidanceCommand.MODE_HOLD: ControlMode.HOLD}\
            .get(msg.mode, ControlMode.NEUTRAL)
        try:
            self.ctrl.set_command(ControlInput(self.now_s(), mode,
                                               msg.desired_heading_rad if mode == ControlMode.HEADING else math.nan,
                                               max(0.0, msg.desired_speed_m_s)))
        except ValueError as exc:
            self.get_logger().error(f"invalid guidance ignored: {exc}", throttle_duration_sec=2.0)

    def on_cmd_vel(self, msg: Twist) -> None:
        if not self.accept_cmd_vel:
            return
        if msg.linear.x < 0:
            self.get_logger().warn("negative surge in /riva/cmd_vel clipped to 0 (no reverse transit)",
                                   throttle_duration_sec=5.0)
        try:
            self.ctrl.set_command(ControlInput(self.now_s(), ControlMode.RATE, speed=max(0.0, msg.linear.x),
                                               yaw_rate=msg.angular.z))
        except ValueError as exc:
            self.get_logger().error(f"invalid cmd_vel ignored: {exc}", throttle_duration_sec=2.0)

    def on_pose(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        try:
            self.ctrl.set_yaw(yaw_from_quaternion(q.x, q.y, q.z, q.w), self.now_s())
        except ValueError:
            pass

    def on_imu(self, msg: Imu) -> None:
        if msg.angular_velocity_covariance[0] >= 0.0:
            self.ctrl.set_gyro(msg.angular_velocity.z, self.now_s())

    def on_timer(self) -> None:
        out = self.ctrl.step(self.now_s())
        self.last = out
        m = MotorRequest()
        m.header.stamp = self.get_clock().now().to_msg()
        m.source = MotorRequest.SOURCE_AUTO
        m.valid = out.valid
        m.left, m.right = float(out.left), float(out.right)
        m.left_thrust_n_est, m.right_thrust_n_est = float(out.left_thrust_n_est), float(out.right_thrust_n_est)
        self.pub.publish(m)

    def on_diag(self) -> None:
        if self.last is None:
            return
        o = self.last
        st = DiagnosticStatus(name="riva_control/motion_controller", hardware_id="riva")
        st.level = DiagnosticStatus.OK if o.valid else DiagnosticStatus.WARN
        st.message = o.mode.name if o.valid else str(o.diagnostics.get("reason", "neutral"))
        vals = {"heading_error_deg": math.degrees(o.heading_error) if math.isfinite(o.heading_error) else float("nan"),
                "surge_cmd": o.surge_cmd, "yaw_cmd": o.yaw_cmd, "left": o.left, "right": o.right}
        vals.update({k: v for k, v in o.diagnostics.items() if isinstance(v, (int, float, bool))})
        st.values = [KeyValue(key=k, value=f"{v:.4g}" if isinstance(v, float) else str(v)) for k, v in vals.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_diag.publish(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
