"""ActuatorCommand -> Gazebo Harmonic thruster, wing and conveyor topics (simulation only).

Subscribes  /riva/actuators/command (riva_interfaces/ActuatorCommand)
Publishes   /riva/thruster_port/cmd_thrust, /riva/thruster_stbd/cmd_thrust (std_msgs/Float64, N)
            /riva/wing_port/cmd_pos, /riva/wing_stbd/cmd_pos (std_msgs/Float64, rad joint q)
            /riva/conveyor/cmd_vel (std_msgs/Float64, roller rad/s)
            /riva/actuators/status (riva_interfaces/ActuatorStatus: simulated MCU)
These ROS topics are mapped to the gz Thruster / JointPositionController /
JointController topics by riva_description/config/ros_gz_bridge.yaml.

The gz Thruster system takes THRUST IN NEWTONS. This bridge forwards the
arbiter's thrust ESTIMATE from the configured ThrustMap, so Gazebo sees the
same seller-claim curve the controller assumes; it is not an independent
plant like the lite simulator's.

The bridge applies the same watchdog as the MCU will: no command for
``watchdog_s`` -> zero thrust.

UNVERIFIED IN ROS/GAZEBO (not executed here).
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

from riva_interfaces.msg import ActuatorCommand, ActuatorStatus

ROLLER_RADIUS_M = 0.030     # riva_description simulation_params.yaml


class GzActuatorBridge(Node):
    def __init__(self) -> None:
        super().__init__("riva_gz_actuator_bridge")
        self.watchdog = self.declare_parameter("watchdog_s", 0.5).value
        self.pub_tp = self.create_publisher(Float64, "/riva/thruster_port/cmd_thrust", 10)
        self.pub_ts = self.create_publisher(Float64, "/riva/thruster_stbd/cmd_thrust", 10)
        self.pub_wp = self.create_publisher(Float64, "/riva/wing_port/cmd_pos", 10)
        self.pub_ws = self.create_publisher(Float64, "/riva/wing_stbd/cmd_pos", 10)
        self.pub_cv = self.create_publisher(Float64, "/riva/conveyor/cmd_vel", 10)
        self.pub_status = self.create_publisher(ActuatorStatus, "/riva/actuators/status", 10)
        self.create_subscription(ActuatorCommand, "/riva/actuators/command", self.on_cmd, 10)
        self.last: ActuatorCommand | None = None
        self.last_t = -math.inf
        self.create_timer(0.02, self.tick)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg: ActuatorCommand) -> None:
        self.last, self.last_t = msg, self.now_s()
        if math.isfinite(msg.wing_port_rad):
            self.pub_wp.publish(Float64(data=msg.wing_port_rad))
        if math.isfinite(msg.wing_stbd_rad):
            self.pub_ws.publish(Float64(data=msg.wing_stbd_rad))
        if math.isfinite(msg.conveyor_m_s):
            self.pub_cv.publish(Float64(data=msg.conveyor_m_s / ROLLER_RADIUS_M))

    def tick(self) -> None:
        fresh = self.last is not None and self.now_s() - self.last_t <= self.watchdog
        tl = self.last.left_thrust_n_est if fresh else 0.0
        tr = self.last.right_thrust_n_est if fresh else 0.0
        self.pub_tp.publish(Float64(data=float(tl)))
        self.pub_ts.publish(Float64(data=float(tr)))
        s = ActuatorStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.last_command_seq = self.last.seq if self.last else 0
        s.armed, s.hardware_estop, s.propulsion_ok = True, False, True
        s.left_norm_applied = float(self.last.left_norm) if fresh else 0.0
        s.right_norm_applied = float(self.last.right_norm) if fresh else 0.0
        s.left_current_a = s.right_current_a = math.nan
        s.wing_port_rad = s.wing_stbd_rad = math.nan
        self.pub_status.publish(s)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GzActuatorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
