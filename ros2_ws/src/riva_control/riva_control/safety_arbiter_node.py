"""ROS 2 wrapper for the SafetyArbiter: the ONLY publisher of /riva/actuators/command.

Subscribes  /riva/control/motor_request  (auto, from the motion controller)
            /riva/manual/motor_request   (manual, from RC / teleop adapters)
            /riva/heartbeat              (std_msgs/Header from the mission supervisor)
            /riva/safety/estop           (std_msgs/Bool, true = trigger software E-stop)
            /riva/actuators/status       (hardware E-stop state from the MCU)
Services    /riva/safety/reset           (std_srvs/Trigger)
Publishes   /riva/actuators/command      (riva_interfaces/ActuatorCommand, 50 Hz)
            /riva/safety/status          (riva_interfaces/SafetyStatus, 10 Hz)

Wing and conveyor commands pass through unchanged for now (NaN = no change);
their interlocks belong to the mechanism controller (P4/P5) and are a
documented gap.

UNVERIFIED IN ROS (core tested; wrapper not executed here).
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Header
from std_srvs.srv import Trigger

from riva_common.ros_params import declare_dataclass
from riva_control.safety_arbiter import ArbiterParams, MotorRequestIn, SafetyArbiter, Source
from riva_interfaces.msg import ActuatorCommand, ActuatorStatus, MotorRequest, SafetyStatus


class SafetyArbiterNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_safety_arbiter")
        self.params = declare_dataclass(self, "arbiter", ArbiterParams())
        self.arb = SafetyArbiter(self.params)
        self.seq = 0
        self.create_subscription(MotorRequest, "/riva/control/motor_request", self.on_auto, 10)
        self.create_subscription(MotorRequest, "/riva/manual/motor_request", self.on_manual, 10)
        self.create_subscription(Header, "/riva/heartbeat", self.on_heartbeat, 10)
        self.create_subscription(Bool, "/riva/safety/estop", self.on_estop, 10)
        self.create_subscription(ActuatorStatus, "/riva/actuators/status", self.on_status, 10)
        self.create_service(Trigger, "/riva/safety/reset", self.on_reset)
        self.pub_cmd = self.create_publisher(ActuatorCommand, "/riva/actuators/command", 10)
        self.pub_status = self.create_publisher(SafetyStatus, "/riva/safety/status", 10)
        self.out = None
        self.create_timer(0.02, self.on_timer)
        self.create_timer(0.1, self.on_status_timer)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_auto(self, m: MotorRequest) -> None:
        self.arb.on_auto(MotorRequestIn(self.now_s(), m.valid, m.left, m.right))

    def on_manual(self, m: MotorRequest) -> None:
        self.arb.on_manual(MotorRequestIn(self.now_s(), m.valid, m.left, m.right))

    def on_heartbeat(self, _: Header) -> None:
        self.arb.on_heartbeat(self.now_s())

    def on_estop(self, m: Bool) -> None:
        if m.data:
            self.arb.trigger_estop("software E-stop topic")
            self.get_logger().error("SOFTWARE E-STOP")

    def on_status(self, m: ActuatorStatus) -> None:
        self.arb.on_hardware_estop(m.hardware_estop)

    def on_reset(self, _req, res):
        ok, why = self.arb.reset_estop(self.now_s())
        res.success, res.message = ok, why
        self.get_logger().warn(f"E-stop reset request: {why}")
        return res

    def on_timer(self) -> None:
        o = self.arb.step(self.now_s())
        self.out = o
        c = ActuatorCommand()
        c.header.stamp = self.get_clock().now().to_msg()
        self.seq += 1
        c.seq = self.seq
        c.source = int(o.source)
        c.left_norm, c.right_norm = float(o.left), float(o.right)
        c.left_esc_us, c.right_esc_us = int(o.left_us), int(o.right_us)
        c.left_thrust_n_est, c.right_thrust_n_est = float(o.left_thrust_n_est), float(o.right_thrust_n_est)
        c.wing_port_rad = c.wing_stbd_rad = c.conveyor_m_s = math.nan
        self.pub_cmd.publish(c)

    def on_status_timer(self) -> None:
        o = self.out
        if o is None:
            return
        s = SafetyStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.state = {Source.NEUTRAL: SafetyStatus.STATE_NEUTRAL, Source.AUTO: SafetyStatus.STATE_AUTO,
                   Source.MANUAL: SafetyStatus.STATE_MANUAL, Source.ESTOP: SafetyStatus.STATE_ESTOP}[o.source]
        s.software_estop = self.arb.estop_latched
        s.hardware_estop = self.arb.hw_estop
        s.manual_active = o.manual_active
        s.auto_command_stale = o.auto_stale
        s.heartbeat_lost = o.heartbeat_lost
        s.active_faults = o.faults
        self.pub_status.publish(s)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyArbiterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
