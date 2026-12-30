"""Manual (teleop) adapter: /riva/manual/cmd_vel (Twist) -> /riva/manual/motor_request.

Use with:  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/riva/manual/cmd_vel

Manual commands are open loop (no heading controller): linear.x in [-1, 1] is
the normalised surge, angular.z in [-1, 1] the normalised turn. The node
publishes only while fresh Twist messages arrive, so releasing the keys lets
the arbiter time manual mode out (dead-man behaviour). The physical RC
receiver path on the ESP32 (P5) is separate and must work without the Pi.

UNVERIFIED IN ROS (not executed here).
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from riva_common.ros_params import declare_dataclass
from riva_control.actuation import MixerParams, mix
from riva_interfaces.msg import MotorRequest


class ManualInputNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_manual_input")
        self.mixer = declare_dataclass(self, "mixer", MixerParams())
        self.scale = self.declare_parameter("max_command", 0.6).value
        self.timeout = self.declare_parameter("timeout_s", 0.5).value
        self.last: tuple[float, Twist] | None = None
        self.create_subscription(Twist, "/riva/manual/cmd_vel", self.on_twist, 10)
        self.pub = self.create_publisher(MotorRequest, "/riva/manual/motor_request", 10)
        self.create_timer(0.05, self.on_timer)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_twist(self, msg: Twist) -> None:
        self.last = (self.now_s(), msg)

    def on_timer(self) -> None:
        if self.last is None or self.now_s() - self.last[0] > self.timeout:
            return
        t = self.last[1]
        surge = max(-1.0, min(1.0, t.linear.x)) * self.scale
        yaw = max(-1.0, min(1.0, t.angular.z)) * self.scale
        left, right = mix(surge, yaw, self.mixer)
        m = MotorRequest()
        m.header.stamp = self.get_clock().now().to_msg()
        m.source = MotorRequest.SOURCE_MANUAL
        m.valid = True
        m.left, m.right = float(left), float(right)
        self.pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ManualInputNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
