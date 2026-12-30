"""ROS 2 wrapper for the Localizer (P1).

Subscribes   /gnss/fix (sensor_msgs/NavSatFix), /imu/data (sensor_msgs/Imu),
             optional GNSS velocity (geometry_msgs/TwistWithCovarianceStamped, ENU)
Publishes    /riva/localization/pose   (nav_msgs/Odometry, frame map -> base_link, 20 Hz)
             /riva/localization/status (riva_interfaces/LocalizationStatus, 10 Hz)
             /riva/localization/path   (nav_msgs/Path, estimated trajectory for RViz)
             TF map -> base_link (optional)

UNVERIFIED IN ROS: the core Localizer is unit-tested; this wrapper was not
run (no ROS installation in the design environment).
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from tf2_ros import TransformBroadcaster

from riva_common.angles import quaternion_from_yaw, wrap_angle, yaw_from_quaternion
from riva_common.ros_params import declare_dataclass, stamp_to_sec
from riva_interfaces.msg import LocalizationStatus
from riva_localization.geodesy import LocalTangentPlane
from riva_localization.localizer import Localizer, LocalizerParams
from riva_localization.sensor_checks import GnssSample, ImuSample


class LocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__("riva_localization")
        self.params = declare_dataclass(self, "localizer", LocalizerParams())
        self.datum = [self.declare_parameter(n, math.nan).value for n in ("datum_lat", "datum_lon", "datum_alt")]
        # GNSS antenna position in base_link (m). URDF gnss_link: x 0.60, y 0.00. 0 for the lite simulator.
        self.lever = (self.declare_parameter("gnss_lever_arm_x", 0.60).value,
                      self.declare_parameter("gnss_lever_arm_y", 0.0).value)
        # yaw correction: + magnetic declination / mounting offset (rad); NED drivers need imu_yaw_is_ned
        self.yaw_offset = self.declare_parameter("imu_yaw_offset_rad", 0.0).value
        self.yaw_is_ned = self.declare_parameter("imu_yaw_is_ned", False).value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        rate = self.declare_parameter("publish_rate_hz", 20.0).value
        vel_topic = self.declare_parameter("gnss_velocity_topic", "").value

        self.loc = Localizer(self.params)
        self.ltp: LocalTangentPlane | None = None
        if all(math.isfinite(v) for v in self.datum):
            self.ltp = LocalTangentPlane(*self.datum)
        self.last_vel: tuple[float, float, float, float] | None = None   # stamp, ve, vn, var

        self.create_subscription(NavSatFix, "/gnss/fix", self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        if vel_topic:
            self.create_subscription(TwistWithCovarianceStamped, vel_topic, self.on_vel, qos_profile_sensor_data)
        self.pub_pose = self.create_publisher(Odometry, "/riva/localization/pose", 10)
        self.pub_status = self.create_publisher(LocalizationStatus, "/riva/localization/status", 10)
        self.pub_path = self.create_publisher(Path, "/riva/localization/path", 1)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.path = Path()
        self.path.header.frame_id = self.map_frame
        self.tick = 0
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info("localization started (datum %s)" % ("from first fix" if self.ltp is None else self.datum))

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        yaw = math.nan
        var = math.nan
        if msg.orientation_covariance[0] >= 0.0:          # -1 means "no orientation" (REP-145)
            try:
                yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
                if self.yaw_is_ned:
                    yaw = math.pi / 2.0 - yaw
                yaw = wrap_angle(yaw + self.yaw_offset)
                var = msg.orientation_covariance[8] if msg.orientation_covariance[8] > 0 else math.nan
            except ValueError:
                yaw = math.nan
        gz = msg.angular_velocity.z if msg.angular_velocity_covariance[0] >= 0.0 else math.nan
        self.loc.process_imu(ImuSample(stamp_to_sec(msg.header.stamp), yaw, var, gz), self.now_s())

    def on_vel(self, msg: TwistWithCovarianceStamped) -> None:
        c = msg.twist.covariance[0]
        self.last_vel = (stamp_to_sec(msg.header.stamp), msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                         c if c > 0 else math.nan)

    def on_fix(self, msg: NavSatFix) -> None:
        if msg.status.status < 0 or not all(math.isfinite(v) for v in (msg.latitude, msg.longitude)):
            return
        alt = msg.altitude if math.isfinite(msg.altitude) else 0.0
        if self.ltp is None:
            self.ltp = LocalTangentPlane(msg.latitude, msg.longitude, alt)
            self.get_logger().info(f"datum set from first fix: {msg.latitude:.7f}, {msg.longitude:.7f}")
        e, n, _ = self.ltp.to_enu(msg.latitude, msg.longitude, alt)
        # antenna -> base_link using the current yaw estimate
        if self.loc.ekf.heading_initialized:
            psi = float(self.loc.ekf.x[4])
            e -= math.cos(psi) * self.lever[0] - math.sin(psi) * self.lever[1]
            n -= math.sin(psi) * self.lever[0] + math.cos(psi) * self.lever[1]
        var = math.nan
        if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            var = 0.5 * (msg.position_covariance[0] + msg.position_covariance[4])
        stamp = stamp_to_sec(msg.header.stamp)
        ve = vn = vv = math.nan
        if self.last_vel and abs(self.last_vel[0] - stamp) < 0.3:
            _, ve, vn, vv = self.last_vel
        self.loc.process_gnss(GnssSample(stamp, e, n, msg.status.status, var, ve, vn, vv), self.now_s())

    def on_timer(self) -> None:
        now = self.now_s()
        est = self.loc.estimate(now)
        stamp = self.get_clock().now().to_msg()
        st = LocalizationStatus()
        st.header.stamp = stamp
        st.header.frame_id = self.map_frame
        st.state = int(est.state)
        st.position_std_m = float(est.position_std)
        st.heading_std_rad = float(est.heading_std)
        st.gnss_ok, st.imu_ok, st.velocity_valid = est.gnss_ok, est.imu_ok, est.velocity_valid
        st.gnss_age_s = float(min(est.gnss_age, 1e6))
        st.imu_age_s = float(min(est.imu_age, 1e6))
        st.gnss_rejected_total = est.gnss_rejected_total
        st.recoveries_total = est.recoveries_total
        st.reasons = est.reasons
        self.tick += 1
        if self.tick % 2 == 0:
            self.pub_status.publish(st)
        if not (self.loc.ekf.position_initialized and self.loc.ekf.heading_initialized):
            return
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.map_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = est.x, est.y
        qx, qy, qz, qw = quaternion_from_yaw(est.yaw)
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = qx, qy
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        P = est.covariance
        cov = [0.0] * 36
        cov[0], cov[1], cov[6], cov[7] = P[0, 0], P[0, 1], P[1, 0], P[1, 1]
        cov[35] = P[4, 4]
        cov[14] = cov[21] = cov[28] = 1e6          # z, roll, pitch not estimated
        od.pose.covariance = cov
        # twist in the child (base_link) frame per nav_msgs/Odometry convention
        c, s = math.cos(est.yaw), math.sin(est.yaw)
        od.twist.twist.linear.x = c * est.vx + s * est.vy
        od.twist.twist.linear.y = -s * est.vx + c * est.vy
        od.twist.twist.angular.z = est.yaw_rate
        tcov = [0.0] * 36
        tcov[0] = tcov[7] = P[2, 2] if est.velocity_valid else 1e6
        tcov[35] = 0.01
        od.twist.covariance = tcov
        self.pub_pose.publish(od)
        if self.tf is not None:
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = est.x, est.y
            tf.transform.rotation = od.pose.pose.orientation
            self.tf.sendTransform(tf)
        if self.tick % 10 == 0:
            ps = PoseStamped()
            ps.header = od.header
            ps.pose = od.pose.pose
            self.path.poses.append(ps)
            self.path.poses = self.path.poses[-2000:]
            self.path.header.stamp = stamp
            self.pub_path.publish(self.path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
