#!/usr/bin/env python3
"""/cmd_vel (Twist) -> differential thrust on /riva/thruster_{port,stbd}/cmd_thrust (N). Watchdog: 0.5 s without cmd_vel -> 0 N.
Use with:  ros2 run teleop_twist_keyboard teleop_twist_keyboard"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
class Mixer(Node):
    def __init__(self):
        super().__init__("riva_teleop_mixer")
        self.declare_parameter("max_thrust_n", 15.7); self.declare_parameter("v_max", 0.40); self.declare_parameter("w_max", 0.6)
        self.p = self.create_publisher(Float64, "/riva/thruster_port/cmd_thrust", 10)
        self.s = self.create_publisher(Float64, "/riva/thruster_stbd/cmd_thrust", 10)
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10); self.last = self.get_clock().now(); self.create_timer(0.1, self.wd)
    def cb(self, m):
        T = self.get_parameter("max_thrust_n").value; v = max(-1.0, min(1.0, m.linear.x / self.get_parameter("v_max").value))
        w = max(-1.0, min(1.0, m.angular.z / self.get_parameter("w_max").value))
        port, stbd = v - w, v + w          # positive yaw (left turn) -> more starboard thrust
        k = max(1.0, abs(port), abs(stbd)); self.send(T * port / k, T * stbd / k); self.last = self.get_clock().now()
    def send(self, a, b):
        self.p.publish(Float64(data=float(a))); self.s.publish(Float64(data=float(b)))
    def wd(self):
        if (self.get_clock().now() - self.last).nanoseconds > 5e8: self.send(0.0, 0.0)
def main():
    rclpy.init(); rclpy.spin(Mixer())
if __name__ == "__main__": main()
