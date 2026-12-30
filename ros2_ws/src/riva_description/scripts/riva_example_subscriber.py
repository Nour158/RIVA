#!/usr/bin/env python3
"""Example subscriber: prints odometry speed, heading, IMU yaw-rate, GNSS fix and bin state once per second."""
import math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Int32, Bool
class Ex(Node):
    def __init__(self):
        super().__init__("riva_example_subscriber"); self.d = {}
        for topic, typ, key in (("/riva/odom", Odometry, "odom"), ("/imu/data", Imu, "imu"), ("/gnss/fix", NavSatFix, "fix"), ("/riva/bin/count", Int32, "count"), ("/riva/bin/full", Bool, "full")):
            self.create_subscription(typ, topic, lambda m, k=key: self.d.__setitem__(k, m), 10)
        self.create_timer(1.0, self.show)
    def show(self):
        o = self.d.get("odom"); i = self.d.get("imu"); f = self.d.get("fix")
        s = []
        if o: s.append(f"speed {math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y):.2f} m/s")
        if i: s.append(f"yaw rate {i.angular_velocity.z:+.2f} rad/s")
        if f: s.append(f"fix {f.latitude:.6f},{f.longitude:.6f}")
        if "count" in self.d: s.append(f"bin {self.d['count'].data} items full={self.d.get('full').data if 'full' in self.d else '?'}")
        self.get_logger().info(" | ".join(s) or "waiting for topics")
def main():
    rclpy.init(); rclpy.spin(Ex())
if __name__ == "__main__": main()
