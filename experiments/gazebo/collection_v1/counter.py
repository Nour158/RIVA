#!/usr/bin/env python3
"""APPROXIMATE waste collection for Gazebo: a debris model whose centre enters the intake box (base_link frame) while the
conveyor runs and the robot is slower than 0.5 m/s is counted as collected and removed from the world (gz service /world/pond/remove).
Publishes /riva/bin/count (Int32), /riva/bin/mass_kg (Float64), /riva/bin/full (Bool, >= 5.0 kg or >= 60 items).
This is a counting model only - it does not simulate belt/debris contact. Not evidence of real collection performance (V10/V22)."""
from sensor_msgs.msg import JointState
import time
import math, subprocess, rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, Float64, Bool
MASS = {"bottle": 0.030, "can": 0.015, "cup": 0.010, "foam": 0.008, "bag": 0.006, "weed": 0.400}
class Collect(Node):
    def __init__(self):
        super().__init__("riva_collection_sim")
        self.declare_parameter("intake_x", [0.50, 0.80]); self.declare_parameter("intake_half_width", 0.20); self.declare_parameter("conveyor_running", True)
        self.belt_time=-1
        self.create_subscription(JointState,"/joint_states",self.belt,10)
        self.odom = None; self.done = set(); self.count = 0; self.mass = 0.0
        self.create_subscription(Odometry, "/riva/odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(TFMessage, "/world/pond/pose/info", self.poses, 10)
        self.pc = self.create_publisher(Int32, "/riva/bin/count", 10); self.pm = self.create_publisher(Float64, "/riva/bin/mass_kg", 10); self.pf = self.create_publisher(Bool, "/riva/bin/full", 10)
    def belt(self,m):
        for name,v in zip(m.name,m.velocity):
            if name.endswith("conveyor_drive_joint"):
                self.belt_time=time.monotonic() if v>0.5 else -1
    def poses(self, msg):
        if self.odom is None or not self.get_parameter("conveyor_running").value: return
        p = self.odom.pose.pose; q = p.orientation; yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        v = math.hypot(self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)
        x0, x1 = self.get_parameter("intake_x").value; hw = self.get_parameter("intake_half_width").value
        for t in msg.transforms:
            n = t.child_frame_id
            if time.monotonic()-self.belt_time>0.3 or n!="debris_foam_03" or n in self.done: continue
            dx = t.transform.translation.x - p.position.x; dy = t.transform.translation.y - p.position.y
            bx = math.cos(yaw) * dx + math.sin(yaw) * dy; by = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if x0 <= bx <= x1 and abs(by) <= hw and v < 0.5:
                self.done.add(n); self.count += 1; self.mass += MASS.get(n.split("_")[1], 0.02)
                subprocess.Popen(["gz", "service", "-s", "/world/pond/remove", "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
                                  "--timeout", "300", "--req", f'name: "{n}" type: MODEL'])
                self.get_logger().info(f"collected {n} (count {self.count}, {self.mass:.2f} kg)")
        self.pc.publish(Int32(data=self.count)); self.pm.publish(Float64(data=self.mass)); self.pf.publish(Bool(data=self.mass >= 5.0 or self.count >= 60))
def main():
    rclpy.init(); rclpy.spin(Collect())
if __name__ == "__main__": main()
