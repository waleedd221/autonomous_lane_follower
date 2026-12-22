"""
ROS 2 Node: /wheel_angles_raw (Float32MultiArray [FL, RL, FR, RR] rad) -> /joint_states.

Subscribes:
  /wheel_angles_raw  std_msgs/msg/Float32MultiArray  (BEST_EFFORT SensorDataQoS)

Publishes:
  /joint_states      sensor_msgs/msg/JointState      (RELIABLE, Pi ROS clock)
"""
import math
from typing import List, Optional, Sequence, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray


class WheelAngleTracker:
    """Tracks continuous wheel angles [rad] and finite-difference velocities [rad/s].

    Detects sudden step resets (e.g. ESP32 rebooting back to 0 rad) and shifts
    internal offsets so downstream wheel_odometry_node never sees a jump.
    """

    def __init__(
        self,
        wheel_signs: Sequence[float] = (1.0, 1.0, 1.0, 1.0),
        reboot_jump_threshold_rad: float = 0.5,
        max_wheel_vel_rad_s: float = 30.0,
    ):
        if len(wheel_signs) != 4:
            raise ValueError('wheel_signs must have exactly 4 entries [FL, RL, FR, RR]')
        self.wheel_signs = [float(s) for s in wheel_signs]
        self.reboot_jump_threshold_rad = float(reboot_jump_threshold_rad)
        self.max_wheel_vel_rad_s = float(max_wheel_vel_rad_s)

        self._prev_raw: Optional[List[float]] = None
        self._prev_time_sec: Optional[float] = None
        self._offsets: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._last_continuous: List[float] = [0.0, 0.0, 0.0, 0.0]

    def update(self, raw_angles: Sequence[float], now_sec: float) -> Tuple[List[float], List[float], bool]:
        """Process one raw [FL, RL, FR, RR] sample and return (positions, velocities, reboot_detected)."""
        if len(raw_angles) < 4:
            raise ValueError('Expected at least 4 wheel angle values [FL, RL, FR, RR]')

        signed = [float(raw_angles[i]) * self.wheel_signs[i] for i in range(4)]
        if not all(math.isfinite(x) for x in signed):
            return list(self._last_continuous), [0.0, 0.0, 0.0, 0.0], False

        if self._prev_raw is None or self._prev_time_sec is None:
            self._prev_raw = signed
            self._prev_time_sec = now_sec
            self._last_continuous = list(signed)
            return list(self._last_continuous), [0.0, 0.0, 0.0, 0.0], False

        dt = now_sec - self._prev_time_sec
        if dt <= 1e-5:
            return list(self._last_continuous), [0.0, 0.0, 0.0, 0.0], False

        # Detect ESP32 reboot/reset:
        #   1) All 4 wheels abruptly drop to ~0.0 rad after being past threshold, OR
        #   2) Any single wheel jumps further than physically plausible in one tick.
        reboot_detected = False
        dropped_to_zero = (
            all(abs(s) < 0.05 for s in signed)
            and any(abs(p) >= self.reboot_jump_threshold_rad for p in self._prev_raw)
        )
        max_step = max(self.reboot_jump_threshold_rad, self.max_wheel_vel_rad_s * dt)
        if dropped_to_zero or any(abs(signed[i] - self._prev_raw[i]) > max_step for i in range(4)):
            reboot_detected = True

        if reboot_detected:
            # Re-anchor offsets so continuous angle stays seamless across the reset
            for i in range(4):
                self._offsets[i] = self._last_continuous[i] - signed[i]
            self._prev_raw = signed
            self._prev_time_sec = now_sec
            return list(self._last_continuous), [0.0, 0.0, 0.0, 0.0], True

        continuous = [signed[i] + self._offsets[i] for i in range(4)]
        velocities = [
            max(-self.max_wheel_vel_rad_s, min(self.max_wheel_vel_rad_s, (continuous[i] - self._last_continuous[i]) / dt))
            for i in range(4)
        ]

        self._prev_raw = signed
        self._prev_time_sec = now_sec
        self._last_continuous = continuous
        return list(continuous), velocities, False


class JointStateBridgeNode(Node):

    def __init__(self):
        super().__init__('joint_state_bridge_node')

        p = self.declare_parameter
        p('wheel_angles_topic', '/wheel_angles_raw')
        p('joint_states_topic', '/joint_states')
        p('frame_id', 'base_link')
        p('joint_names', [
            'front_left_wheel_joint',
            'rear_left_wheel_joint',
            'front_right_wheel_joint',
            'rear_right_wheel_joint',
        ])
        p('wheel_signs', [1.0, 1.0, 1.0, 1.0])
        p('reboot_jump_threshold_rad', 0.5)
        p('max_wheel_vel_rad_s', 30.0)

        g = lambda name: self.get_parameter(name).value
        self.frame_id = str(g('frame_id'))
        self.joint_names = [str(n) for n in g('joint_names')]
        if len(self.joint_names) != 4:
            raise ValueError('joint_names must contain 4 names matching [FL, RL, FR, RR]')

        self.tracker = WheelAngleTracker(
            wheel_signs=g('wheel_signs'),
            reboot_jump_threshold_rad=float(g('reboot_jump_threshold_rad')),
            max_wheel_vel_rad_s=float(g('max_wheel_vel_rad_s')),
        )

        self.pub_js = self.create_publisher(JointState, str(g('joint_states_topic')), 20)
        self.create_subscription(
            Float32MultiArray,
            str(g('wheel_angles_topic')),
            self.on_wheel_angles,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'joint_state_bridge_node started ({g("wheel_angles_topic")} -> {g("joint_states_topic")})'
        )

    def on_wheel_angles(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 4:
            self.get_logger().warn(
                f'Expected 4 wheel angles [FL, RL, FR, RR], got {len(msg.data)}',
                throttle_duration_sec=2.0,
            )
            return

        now_msg = self.get_clock().now().to_msg()
        now_sec = float(now_msg.sec) + 1e-9 * float(now_msg.nanosec)
        positions, velocities, reboot_detected = self.tracker.update(msg.data[:4], now_sec)
        if reboot_detected:
            self.get_logger().warn('Detected wheel angle step/reset (ESP32 reboot?); re-anchored smoothly')

        js = JointState()
        js.header.stamp = now_msg
        js.header.frame_id = self.frame_id
        js.name = list(self.joint_names)
        js.position = positions
        js.velocity = velocities
        self.pub_js.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
