"""Lightweight simulator as a ROS 2 node (Gazebo fallback for VMs and weak laptops).

Integrates the 3-DOF vessel at 100 Hz (wall-clock timer) and plays the parts
that Gazebo + the MCU would play:

Subscribes  /riva/actuators/command (riva_interfaces/ActuatorCommand) -> thruster commands
Publishes   /gnss/fix (sensor_msgs/NavSatFix, 5 Hz, mock NEO-M8N)
            /imu/data (sensor_msgs/Imu, 50 Hz, mock BNO085)
            /riva/actuators/status (simulated MCU echo + watchdog)
            /riva/battery (sensor_msgs/BatteryState, crude energy model)
            /riva/perception/obstacles (from the configured obstacle list)
            /riva/vision/target (from the configured target, inside the camera FOV)
            /riva/sim/ground_truth/odom (nav_msgs/Odometry, EVALUATION ONLY)
            TF map -> sim_truth (ground-truth marker for RViz)

The simulated MCU watchdog sets the thrusters neutral if no command arrives
for ``mcu_watchdog_s`` (mirrors the hardware cmd_timeout_ms = 500 in
riva_description/config/hardware_interface.yaml).

UNVERIFIED IN ROS: the simulation core runs in the lite-sim tests; this ROS
wrapper was not executed (no ROS in the design environment).
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster

from riva_common.angles import angle_difference, quaternion_from_yaw
from riva_common.ros_params import declare_dataclass
from riva_interfaces.msg import ActuatorCommand, ActuatorStatus, Obstacle, ObstacleArray, VisionTarget
from riva_localization.geodesy import LocalTangentPlane
from riva_simulation.sensors import GnssMockParams, ImuMockParams, MockGnss, MockImu
from riva_simulation.vessel import CurrentModel, Vessel, VesselParams, VesselState


class SimLiteNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_sim_lite")
        vp = declare_dataclass(self, "vessel", VesselParams())
        cur = declare_dataclass(self, "current", CurrentModel())
        seed = int(self.declare_parameter("seed", 1).value)
        self.gnss = MockGnss(declare_dataclass(self, "gnss", GnssMockParams()), seed)
        self.imu = MockImu(declare_dataclass(self, "imu", ImuMockParams()), seed)
        datum = [self.declare_parameter(n, d).value for n, d in
                 (("datum_lat", 31.2001), ("datum_lon", 29.9187), ("datum_alt", 0.0))]
        self.ltp = LocalTangentPlane(*datum)
        start = [self.declare_parameter(n, 0.0).value for n in ("start_x", "start_y", "start_yaw")]
        self.vessel = Vessel(vp, cur, VesselState(x=start[0], y=start[1], psi=start[2]))
        flat = self.declare_parameter("obstacles", [0.0]).value           # x, y, radius triples
        self.obstacles = [tuple(flat[i:i + 3]) for i in range(0, len(flat) - 2, 3)]
        tgt = self.declare_parameter("target", [0.0]).value              # x, y (empty = none)
        self.target = (tgt[0], tgt[1]) if len(tgt) == 2 else None
        self.watchdog = self.declare_parameter("mcu_watchdog_s", 0.5).value
        self.battery_wh = self.declare_parameter("battery_wh", 348.0).value
        self.capacity_wh = self.battery_wh
        self.dt = 0.01
        self.cmd: ActuatorCommand | None = None
        self.cmd_time = -math.inf
        self.t = 0.0
        self.create_subscription(ActuatorCommand, "/riva/actuators/command", self.on_cmd, 10)
        self.pub_fix = self.create_publisher(NavSatFix, "/gnss/fix", 10)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 10)
        self.pub_truth = self.create_publisher(Odometry, "/riva/sim/ground_truth/odom", 10)
        self.pub_status = self.create_publisher(ActuatorStatus, "/riva/actuators/status", 10)
        self.pub_batt = self.create_publisher(BatteryState, "/riva/battery", 10)
        self.pub_obs = self.create_publisher(ObstacleArray, "/riva/perception/obstacles", 10)
        self.pub_tgt = self.create_publisher(VisionTarget, "/riva/vision/target", 10)
        self.tf = TransformBroadcaster(self)
        self.k = 0
        self.create_timer(self.dt, self.step)
        self.get_logger().warn("LITE SIMULATOR: estimated hydrodynamics, mock sensors - not a physical result")

    def on_cmd(self, msg: ActuatorCommand) -> None:
        self.cmd = msg
        self.cmd_time = self.t

    def step(self) -> None:
        self.t += self.dt
        self.k += 1
        fresh = self.cmd is not None and self.t - self.cmd_time <= self.watchdog
        left = self.cmd.left_norm if fresh else 0.0
        right = self.cmd.right_norm if fresh else 0.0
        st = self.vessel.step(left, right, self.dt)
        p_prop = sum(12.8 * 12.0 * (abs(th) / 15.7) ** 1.5 for th in (st.thrust_l, st.thrust_r))
        self.battery_wh -= (p_prop + 40.0) * self.dt / 3600.0
        stamp = self.get_clock().now().to_msg()
        vx, vy = self.vessel.velocity_map()
        g = self.gnss.sample(self.t, st.x, st.y, vx, vy)
        if g is not None:
            lat, lon, alt = self.ltp.to_geodetic(g.east, g.north, 0.0)
            fix = NavSatFix()
            fix.header.stamp = stamp
            fix.header.frame_id = "gnss_link"
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.status.service = NavSatStatus.SERVICE_GPS
            fix.latitude, fix.longitude, fix.altitude = lat, lon, alt
            fix.position_covariance = [g.var, 0.0, 0.0, 0.0, g.var, 0.0, 0.0, 0.0, 4 * g.var]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            self.pub_fix.publish(fix)
        im = self.imu.sample(self.t, st.psi, st.r)
        if im is not None:
            m = Imu()
            m.header.stamp = stamp
            m.header.frame_id = "imu_link"
            if math.isfinite(im.yaw):
                qx, qy, qz, qw = quaternion_from_yaw(im.yaw)
                m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = qx, qy, qz, qw
                m.orientation_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, im.yaw_var]
            else:
                m.orientation_covariance[0] = -1.0
            m.angular_velocity.z = im.gyro_z
            m.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
            m.linear_acceleration_covariance[0] = -1.0
            self.pub_imu.publish(m)
        if self.k % 5 == 0:
            od = Odometry()
            od.header.stamp = stamp
            od.header.frame_id = "map"
            od.child_frame_id = "sim_truth"
            od.pose.pose.position.x, od.pose.pose.position.y = st.x, st.y
            q = quaternion_from_yaw(st.psi)
            od.pose.pose.orientation.x, od.pose.pose.orientation.y = q[0], q[1]
            od.pose.pose.orientation.z, od.pose.pose.orientation.w = q[2], q[3]
            od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = st.u, st.v, st.r
            self.pub_truth.publish(od)
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = "sim_truth"
            tf.transform.translation.x, tf.transform.translation.y = st.x, st.y
            tf.transform.rotation = od.pose.pose.orientation
            self.tf.sendTransform(tf)
            s = ActuatorStatus()
            s.header.stamp = stamp
            s.last_command_seq = self.cmd.seq if self.cmd else 0
            s.armed, s.hardware_estop, s.propulsion_ok = True, False, True
            s.left_norm_applied, s.right_norm_applied = float(left), float(right)
            s.left_current_a = s.right_current_a = math.nan
            s.wing_port_rad = s.wing_stbd_rad = math.nan
            self.pub_status.publish(s)
        if self.k % 20 == 0:
            self._publish_perception(stamp, st)
        if self.k % 100 == 0:
            b = BatteryState()
            b.header.stamp = stamp
            b.voltage = float("nan")
            b.percentage = max(0.0, self.battery_wh / self.capacity_wh)
            b.present = True
            self.pub_batt.publish(b)

    def _publish_perception(self, stamp, st) -> None:
        arr = ObstacleArray()
        arr.header.stamp = stamp
        arr.header.frame_id = "base_link"
        for ox, oy, rad in self.obstacles:
            rng = math.hypot(ox - st.x, oy - st.y)
            brg = angle_difference(math.atan2(oy - st.y, ox - st.x), st.psi)
            if rng - rad <= 15.0 and abs(brg) <= math.radians(60):
                arr.obstacles.append(Obstacle(range_m=rng, bearing_rad=brg, radius_m=rad))
        self.pub_obs.publish(arr)
        if self.target is not None:
            rng = math.hypot(self.target[0] - st.x, self.target[1] - st.y)
            brg = angle_difference(math.atan2(self.target[1] - st.y, self.target[0] - st.x), st.psi)
            t = VisionTarget()
            t.header.stamp = stamp
            t.header.frame_id = "base_link"
            t.detected = abs(brg) <= math.radians(22.6) and rng < 12.0
            t.bearing_rad, t.range_m, t.confidence, t.label = brg, rng, 0.9, "sim_bottle"
            self.pub_tgt.publish(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimLiteNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
