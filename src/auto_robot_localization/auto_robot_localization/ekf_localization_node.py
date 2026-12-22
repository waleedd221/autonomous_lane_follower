"""
ROS 2 Node: Custom 2D Extended Kalman Filter Localization.

Subscribes:
  /odom_raw                    nav_msgs/msg/Odometry  (from wheel_odometry_node)
  /imu/data                    sensor_msgs/msg/Imu    (from imu_processor_node)

Publishes:
  /odometry/filtered           nav_msgs/msg/Odometry  (fused pose & twist)
  /localization/distance_traveled std_msgs/msg/Float32 (cumulative path length [m])

Broadcasts TF:
  odom -> base_link
"""
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster

from auto_robot_localization.ekf_core import ExtendedKalmanFilter2D
from auto_robot_localization.kinematics import quaternion_to_yaw, wrap_to_pi, yaw_to_quaternion


class EkfLocalizationNode(Node):

    def __init__(self):
        super().__init__('ekf_localization')

        p = self.declare_parameter
        p('odom_raw_topic', '/odom_raw')
        p('imu_topic', '/imu/data')
        p('filtered_odom_topic', '/odometry/filtered')
        p('distance_topic', '/localization/distance_traveled')
        p('odom_frame', 'odom')
        p('base_frame', 'base_link')
        p('publish_tf', True)
        p('publish_rate_hz', 30.0)
        p('fuse_imu_yaw', True)
        p('initial_x', 0.0)
        p('initial_y', 0.0)
        p('initial_yaw', 0.0)
        p('sigma_accel_linear', 0.8)
        p('sigma_accel_angular', 2.0)
        # Measurement variances; 0.0 = use the covariance in the message
        p('wheel_v_variance', 0.0)
        p('wheel_wz_variance', 0.0)
        p('gyro_wz_variance', 0.0)
        # Take travelled distance from the encoders instead of integrating v * dt
        p('use_wheel_distance', True)
        # Gaps longer than gap_sec take their motion from the encoders; beyond
        # max_gap_sec (keep equal to wheel_odometry) the filter just resynchronizes
        p('gap_sec', 0.25)
        p('max_gap_sec', 5.0)

        g = lambda name: self.get_parameter(name).value
        self.odom_frame = str(g('odom_frame'))
        self.base_frame = str(g('base_frame'))
        self.publish_tf = bool(g('publish_tf'))
        self.fuse_imu_yaw = bool(g('fuse_imu_yaw'))

        self.ekf = ExtendedKalmanFilter2D(
            initial_x=float(g('initial_x')),
            initial_y=float(g('initial_y')),
            initial_yaw=float(g('initial_yaw')),
            sigma_accel_linear=float(g('sigma_accel_linear')),
            sigma_accel_angular=float(g('sigma_accel_angular')),
        )

        self.wheel_v_var = float(g('wheel_v_variance'))
        self.wheel_wz_var = float(g('wheel_wz_variance'))
        self.gyro_wz_var = float(g('gyro_wz_variance'))
        self.use_wheel_distance = bool(g('use_wheel_distance'))
        self.gap_sec = float(g('gap_sec'))
        self.max_gap_sec = float(g('max_gap_sec'))
        self._prev_raw_pose = None

        self._last_time_sec: Optional[float] = None
        self._last_stamp = None

        self.tf_broadcaster = TransformBroadcaster(self)
        self.pub_odom = self.create_publisher(Odometry, str(g('filtered_odom_topic')), 20)
        self.pub_dist = self.create_publisher(Float32, str(g('distance_topic')), 10)

        self.create_subscription(Odometry, str(g('odom_raw_topic')), self.on_wheel_odom, 20)
        self.create_subscription(Imu, str(g('imu_topic')), self.on_imu, qos_profile_sensor_data)

        rate = max(float(g('publish_rate_hz')), 1.0)
        self.create_timer(1.0 / rate, self.publish_state)

        self.get_logger().info(
            f'Custom 2D EKF started -> {g("filtered_odom_topic")} '
            f'(TF {self.odom_frame}->{self.base_frame}: {self.publish_tf})'
        )

    def _advance_prediction(self, stamp) -> None:
        t = float(stamp.sec) + 1e-9 * float(stamp.nanosec)
        if t <= 0.0:
            now_msg = self.get_clock().now().to_msg()
            t = float(now_msg.sec) + 1e-9 * float(now_msg.nanosec)
            stamp = now_msg

        self._last_stamp = stamp
        if self._last_time_sec is None:
            self._last_time_sec = t
            return

        dt = t - self._last_time_sec
        if 0.0 < dt <= self.max_gap_sec:
            if dt > self.gap_sec and self.use_wheel_distance:
                self.ekf.predict_gap(dt)
            else:
                self.ekf.predict(dt)
            self._last_time_sec = t
        elif dt > self.max_gap_sec or dt < -1.0:
            # Long pause, or the clock jumped back (simulation reset): resynchronize
            self._last_time_sec = t

    def on_wheel_odom(self, msg: Odometry) -> None:
        self._advance_prediction(msg.header.stamp)
        v_meas = msg.twist.twist.linear.x
        w_meas = msg.twist.twist.angular.z
        var_v = msg.twist.covariance[0] if msg.twist.covariance[0] > 0.0 else 0.0025
        var_w = msg.twist.covariance[35] if msg.twist.covariance[35] > 0.0 else 0.09
        if self.use_wheel_distance:
            self._correct_motion(msg.pose.pose)
        self.ekf.update_wheel_twist(
            v_meas, w_meas,
            var_v=self.wheel_v_var or var_v,
            var_omega=self.wheel_wz_var or var_w,
        )

    def _correct_motion(self, pose) -> None:
        q = pose.orientation
        cur = (pose.position.x, pose.position.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        prev, self._prev_raw_pose = self._prev_raw_pose, cur
        if prev is None:
            return
        dyaw = wrap_to_pi(cur[2] - prev[2])
        mid = prev[2] + 0.5 * dyaw
        ds = (cur[0] - prev[0]) * math.cos(mid) + (cur[1] - prev[1]) * math.sin(mid)
        self.ekf.correct_wheel_motion(ds, dyaw)

    def on_imu(self, msg: Imu) -> None:
        self._advance_prediction(msg.header.stamp)
        wz = msg.angular_velocity.z
        var_wz = (
            msg.angular_velocity_covariance[8]
            if msg.angular_velocity_covariance[8] > 0.0
            else 0.0004
        )
        var_wz = self.gyro_wz_var or var_wz

        yaw_meas = None
        var_yaw = 0.0025
        if self.fuse_imu_yaw and msg.orientation_covariance[0] != -1.0:
            q = msg.orientation
            if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-6:
                yaw_meas = quaternion_to_yaw(q.x, q.y, q.z, q.w)
                if msg.orientation_covariance[8] > 0.0:
                    var_yaw = msg.orientation_covariance[8]

        self.ekf.update_imu(wz, var_omega=var_wz, yaw_meas=yaw_meas, var_yaw=var_yaw)

    def publish_state(self) -> None:
        now_clock = self.get_clock().now()
        if now_clock.nanoseconds == 0 and self._last_stamp is None:
            # Wait for /clock when use_sim_time is True
            return

        stamp = self._last_stamp if self._last_stamp is not None else now_clock.to_msg()
        px, py, yaw, vx, wz = (float(v) for v in self.ekf.x)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        P = self.ekf.P

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = px
        odom.pose.pose.position.y = py
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        pose_cov = [0.0] * 36
        pose_cov[0] = float(P[0, 0])
        pose_cov[1] = float(P[0, 1])
        pose_cov[5] = float(P[0, 2])
        pose_cov[6] = float(P[1, 0])
        pose_cov[7] = float(P[1, 1])
        pose_cov[11] = float(P[1, 2])
        pose_cov[14] = 1e6
        pose_cov[21] = 1e6
        pose_cov[28] = 1e6
        pose_cov[30] = float(P[2, 0])
        pose_cov[31] = float(P[2, 1])
        pose_cov[35] = float(P[2, 2])
        odom.pose.covariance = pose_cov

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        twist_cov = [0.0] * 36
        twist_cov[0] = float(P[3, 3])
        twist_cov[7] = 1e-4
        twist_cov[14] = 1e6
        twist_cov[21] = 1e6
        twist_cov[28] = 1e6
        twist_cov[35] = float(P[4, 4])
        odom.twist.covariance = twist_cov

        self.pub_odom.publish(odom)
        self.pub_dist.publish(Float32(data=float(self.ekf.distance_traveled)))

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = px
            tf_msg.transform.translation.y = py
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = EkfLocalizationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
