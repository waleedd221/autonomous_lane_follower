"""
ROS 2 Node: /imu/raw (Float32MultiArray [ax, ay, az, gx, gy, gz]) -> /imu (sensor_msgs/Imu).

Low-level ESP32 calibrates MPU6050 before sending:
  ax, ay, az  [m/s^2]
  gx, gy, gz  [rad/s]

Subscribes:
  /imu/raw  std_msgs/msg/Float32MultiArray  (BEST_EFFORT SensorDataQoS)

Publishes:
  /imu      sensor_msgs/msg/Imu             (RELIABLE, Pi ROS clock, frame_id='imu_link')
"""
import math
from typing import Dict, Optional, Sequence, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw [rad] to quaternion (x, y, z, w)."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class ImuRawConverter:
    """Packs raw 6-axis IMU samples [ax, ay, az, gx, gy, gz] with signs & covariances."""

    def __init__(
        self,
        accel_signs: Sequence[float] = (1.0, 1.0, 1.0),
        gyro_signs: Sequence[float] = (1.0, 1.0, 1.0),
        integrate_yaw: bool = False,
        orientation_yaw_variance: float = 0.01,
        angular_velocity_variance: float = 0.0004,
        linear_acceleration_variance: float = 0.04,
    ):
        if len(accel_signs) != 3 or len(gyro_signs) != 3:
            raise ValueError('accel_signs and gyro_signs must each have 3 elements')
        self.accel_signs = [float(s) for s in accel_signs]
        self.gyro_signs = [float(s) for s in gyro_signs]
        self.integrate_yaw = bool(integrate_yaw)
        self.var_yaw = float(orientation_yaw_variance)
        self.var_gyro = float(angular_velocity_variance)
        self.var_acc = float(linear_acceleration_variance)

        self._yaw = 0.0
        self._prev_time_sec: Optional[float] = None

    def convert(self, data: Sequence[float], now_sec: float) -> Optional[Dict]:
        """Return unpacked IMU dict or None if invalid/incomplete."""
        if len(data) < 6:
            return None
        vals = [float(data[i]) for i in range(6)]
        if not all(math.isfinite(v) for v in vals):
            return None

        ax, ay, az = (vals[i] * self.accel_signs[i] for i in range(3))
        gx, gy, gz = (vals[3 + i] * self.gyro_signs[i] for i in range(3))

        if self.integrate_yaw:
            if self._prev_time_sec is not None:
                dt = now_sec - self._prev_time_sec
                if 0.0 < dt <= 0.5:
                    self._yaw += gz * dt
            self._prev_time_sec = now_sec
            orientation = yaw_to_quaternion(self._yaw)
            orientation_cov = [
                1e6, 0.0, 0.0,
                0.0, 1e6, 0.0,
                0.0, 0.0, self.var_yaw,
            ]
        else:
            # Standard ROS 2 REP-145 gyro-only convention: orientation_covariance[0] = -1
            orientation = (0.0, 0.0, 0.0, 1.0)
            orientation_cov = [-1.0] + [0.0] * 8

        return {
            'linear_acceleration': (ax, ay, az),
            'angular_velocity': (gx, gy, gz),
            'orientation': orientation,
            'orientation_covariance': orientation_cov,
            'angular_velocity_covariance': [
                self.var_gyro, 0.0, 0.0,
                0.0, self.var_gyro, 0.0,
                0.0, 0.0, self.var_gyro,
            ],
            'linear_acceleration_covariance': [
                self.var_acc, 0.0, 0.0,
                0.0, self.var_acc, 0.0,
                0.0, 0.0, self.var_acc,
            ],
        }


class ImuBridgeNode(Node):

    def __init__(self):
        super().__init__('imu_bridge_node')

        p = self.declare_parameter
        p('imu_raw_topic', '/imu/raw')
        p('imu_topic', '/imu')
        p('frame_id', 'imu_link')
        p('accel_signs', [1.0, 1.0, 1.0])
        p('gyro_signs', [1.0, 1.0, 1.0])
        p('integrate_yaw', False)
        p('orientation_yaw_variance', 0.01)
        p('angular_velocity_variance', 0.0004)
        p('linear_acceleration_variance', 0.04)

        g = lambda name: self.get_parameter(name).value
        self.frame_id = str(g('frame_id'))
        self.converter = ImuRawConverter(
            accel_signs=g('accel_signs'),
            gyro_signs=g('gyro_signs'),
            integrate_yaw=bool(g('integrate_yaw')),
            orientation_yaw_variance=float(g('orientation_yaw_variance')),
            angular_velocity_variance=float(g('angular_velocity_variance')),
            linear_acceleration_variance=float(g('linear_acceleration_variance')),
        )

        self.pub_imu = self.create_publisher(Imu, str(g('imu_topic')), 20)
        self.create_subscription(
            Float32MultiArray,
            str(g('imu_raw_topic')),
            self.on_imu_raw,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'imu_bridge_node started ({g("imu_raw_topic")} -> {g("imu_topic")}, '
            f'frame_id={self.frame_id}, integrate_yaw={self.converter.integrate_yaw})'
        )

    def on_imu_raw(self, msg: Float32MultiArray) -> None:
        now_msg = self.get_clock().now().to_msg()
        now_sec = float(now_msg.sec) + 1e-9 * float(now_msg.nanosec)
        packed = self.converter.convert(msg.data, now_sec)
        if packed is None:
            self.get_logger().warn(
                f'Expected 6 finite IMU values [ax, ay, az, gx, gy, gz], got {len(msg.data)}',
                throttle_duration_sec=2.0,
            )
            return

        out = Imu()
        out.header.stamp = now_msg
        out.header.frame_id = self.frame_id

        qx, qy, qz, qw = packed['orientation']
        out.orientation.x = qx
        out.orientation.y = qy
        out.orientation.z = qz
        out.orientation.w = qw
        out.orientation_covariance = packed['orientation_covariance']

        gx, gy, gz = packed['angular_velocity']
        out.angular_velocity.x = gx
        out.angular_velocity.y = gy
        out.angular_velocity.z = gz
        out.angular_velocity_covariance = packed['angular_velocity_covariance']

        ax, ay, az = packed['linear_acceleration']
        out.linear_acceleration.x = ax
        out.linear_acceleration.y = ay
        out.linear_acceleration.z = az
        out.linear_acceleration_covariance = packed['linear_acceleration_covariance']

        self.pub_imu.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
