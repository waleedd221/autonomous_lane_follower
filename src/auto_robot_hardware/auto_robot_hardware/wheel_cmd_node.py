"""
ROS 2 Node: /cmd_vel (Twist) -> /wheel_cmd (Float32MultiArray [FL, RL, FR, RR] rad/s).

Subscribes:
  /cmd_vel      geometry_msgs/msg/Twist
  /robot/estop  std_msgs/msg/Bool

Publishes:
  /wheel_cmd    std_msgs/msg/Float32MultiArray  [FL, RL, FR, RR] in rad/s (RELIABLE)
"""
import math
from typing import List, Sequence

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32MultiArray


def clamp(value: float, limit: float) -> float:
    """Clamp value symmetrically to [-limit, +limit]."""
    lim = abs(float(limit))
    if not math.isfinite(value):
        return 0.0
    return max(-lim, min(lim, float(value)))


def twist_to_wheel_rad_s(
    linear_x: float,
    angular_z: float,
    wheel_radius: float,
    wheel_separation: float,
    max_linear_vel: float = 0.35,
    max_angular_vel: float = 1.0,
    max_wheel_rad_s: float = 15.0,
    wheel_signs: Sequence[float] = (1.0, 1.0, 1.0, 1.0),
) -> List[float]:
    """Convert body twist (v, omega) to [FL, RL, FR, RR] wheel angular velocities [rad/s]."""
    if wheel_radius <= 0.0:
        raise ValueError('wheel_radius must be positive')
    if len(wheel_signs) != 4:
        raise ValueError('wheel_signs must have exactly 4 entries [FL, RL, FR, RR]')

    v = clamp(linear_x, max_linear_vel)
    w = clamp(angular_z, max_angular_vel)
    v_left = v - 0.5 * w * wheel_separation
    v_right = v + 0.5 * w * wheel_separation

    w_left = v_left / wheel_radius
    w_right = v_right / wheel_radius
    raw = (w_left, w_left, w_right, w_right)
    return [clamp(raw[i] * float(wheel_signs[i]), max_wheel_rad_s) for i in range(4)]


class WheelCmdNode(Node):

    def __init__(self):
        super().__init__('wheel_cmd_node')

        p = self.declare_parameter
        p('cmd_vel_topic', '/cmd_vel')
        p('estop_topic', '/robot/estop')
        p('wheel_cmd_topic', '/wheel_cmd')
        p('wheel_radius', 0.034)
        p('wheel_separation', 0.2697)
        p('max_linear_vel', 0.35)
        p('max_angular_vel', 1.0)
        p('max_wheel_rad_s', 15.0)
        p('cmd_timeout_sec', 0.5)
        p('publish_rate_hz', 20.0)
        p('wheel_signs', [1.0, 1.0, 1.0, 1.0])

        g = lambda name: self.get_parameter(name).value
        self.wheel_radius = float(g('wheel_radius'))
        self.wheel_separation = float(g('wheel_separation'))
        self.max_linear_vel = float(g('max_linear_vel'))
        self.max_angular_vel = float(g('max_angular_vel'))
        self.max_wheel_rad_s = float(g('max_wheel_rad_s'))
        self.cmd_timeout_sec = float(g('cmd_timeout_sec'))
        self.wheel_signs = [float(s) for s in g('wheel_signs')]
        if len(self.wheel_signs) != 4:
            raise ValueError('wheel_signs must contain 4 elements [FL, RL, FR, RR]')

        self._last_v = 0.0
        self._last_w = 0.0
        self._last_cmd_ns = None
        self._estop = False

        self.pub_cmd = self.create_publisher(Float32MultiArray, str(g('wheel_cmd_topic')), 10)
        self.create_subscription(Twist, str(g('cmd_vel_topic')), self.on_cmd_vel, 10)
        self.create_subscription(Bool, str(g('estop_topic')), self.on_estop, 10)

        rate = max(float(g('publish_rate_hz')), 1.0)
        self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            f'wheel_cmd_node started ({g("cmd_vel_topic")} -> {g("wheel_cmd_topic")} '
            f'[FL, RL, FR, RR] rad/s, r={self.wheel_radius:.3f} m, L={self.wheel_separation:.4f} m)'
        )

    def _publish_wheels(self, wheels: List[float]) -> None:
        msg = Float32MultiArray()
        msg.data = [float(x) for x in wheels]
        self.pub_cmd.publish(msg)

    def publish_zero(self) -> None:
        self._publish_wheels([0.0, 0.0, 0.0, 0.0])

    def on_estop(self, msg: Bool) -> None:
        prev = self._estop
        self._estop = bool(msg.data)
        if self._estop:
            self._last_v = 0.0
            self._last_w = 0.0
            self.publish_zero()
            if not prev:
                self.get_logger().warn('E-STOP engaged: publishing zero wheel velocity')
        elif prev:
            self.get_logger().info('E-STOP released')

    def on_cmd_vel(self, msg: Twist) -> None:
        if self._estop:
            self.publish_zero()
            return
        self._last_v = float(msg.linear.x)
        self._last_w = float(msg.angular.z)
        self._last_cmd_ns = self.get_clock().now().nanoseconds
        wheels = twist_to_wheel_rad_s(
            self._last_v,
            self._last_w,
            self.wheel_radius,
            self.wheel_separation,
            self.max_linear_vel,
            self.max_angular_vel,
            self.max_wheel_rad_s,
            self.wheel_signs,
        )
        self._publish_wheels(wheels)

    def on_timer(self) -> None:
        if self._estop or self._last_cmd_ns is None:
            self.publish_zero()
            return
        age_sec = (self.get_clock().now().nanoseconds - self._last_cmd_ns) * 1e-9
        if age_sec > self.cmd_timeout_sec:
            self._last_v = 0.0
            self._last_w = 0.0
            self.publish_zero()
            return
        wheels = twist_to_wheel_rad_s(
            self._last_v,
            self._last_w,
            self.wheel_radius,
            self.wheel_separation,
            self.max_linear_vel,
            self.max_angular_vel,
            self.max_wheel_rad_s,
            self.wheel_signs,
        )
        self._publish_wheels(wheels)


def main(args=None):
    rclpy.init(args=args)
    node = WheelCmdNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_zero()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
