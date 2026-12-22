"""
ROS 2 Node: /tof/raw (Int32 distance in mm) -> /tof/scan (sensor_msgs/LaserScan).

Subscribes:
  /tof/raw   std_msgs/msg/Int32         (BEST_EFFORT SensorDataQoS, raw mm from VL53L0X)

Publishes:
  /tof/scan  sensor_msgs/msg/LaserScan  (RELIABLE, Pi ROS clock, frame_id='tof_link')
"""
import math
from typing import List

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32


def raw_tof_to_meters(
    raw_value: int,
    unit_scale: float = 0.001,
    range_min: float = 0.03,
    range_max: float = 2.00,
) -> float:
    """Convert raw ToF integer reading (default mm) to meters; out-of-range -> inf."""
    if raw_value <= 0:
        return math.inf
    dist_m = float(raw_value) * float(unit_scale)
    if not math.isfinite(dist_m) or dist_m < range_min or dist_m > range_max:
        return math.inf
    return dist_m


def make_scan_ranges(distance_m: float, num_beams: int = 1) -> List[float]:
    """Return a LaserScan ranges array populated with the ToF measurement."""
    return [float(distance_m)] * max(1, int(num_beams))


class TofBridgeNode(Node):

    def __init__(self):
        super().__init__('tof_bridge_node')

        p = self.declare_parameter
        p('tof_raw_topic', '/tof/raw')
        p('tof_scan_topic', '/tof/scan')
        p('frame_id', 'tof_link')
        p('unit_scale', 0.001)
        p('range_min', 0.03)
        p('range_max', 2.00)
        p('fov_rad', 0.4363)
        p('num_beams', 1)

        g = lambda name: self.get_parameter(name).value
        self.frame_id = str(g('frame_id'))
        self.unit_scale = float(g('unit_scale'))
        self.range_min = float(g('range_min'))
        self.range_max = float(g('range_max'))
        self.fov_rad = float(g('fov_rad'))
        self.num_beams = max(1, int(g('num_beams')))

        self.pub_scan = self.create_publisher(LaserScan, str(g('tof_scan_topic')), 10)
        self.create_subscription(
            Int32,
            str(g('tof_raw_topic')),
            self.on_tof_raw,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'tof_bridge_node started ({g("tof_raw_topic")} -> {g("tof_scan_topic")}, '
            f'range=[{self.range_min:.2f}, {self.range_max:.2f}] m)'
        )

    def on_tof_raw(self, msg: Int32) -> None:
        dist_m = raw_tof_to_meters(
            int(msg.data),
            unit_scale=self.unit_scale,
            range_min=self.range_min,
            range_max=self.range_max,
        )

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.frame_id
        if self.num_beams == 1:
            scan.angle_min = 0.0
            scan.angle_max = 0.0
            scan.angle_increment = 0.0
        else:
            half_fov = 0.5 * self.fov_rad
            scan.angle_min = -half_fov
            scan.angle_max = half_fov
            scan.angle_increment = self.fov_rad / float(self.num_beams - 1)
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = make_scan_ranges(dist_m, self.num_beams)
        self.pub_scan.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = TofBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
