"""
ROS2 node: camera image -> lane offset / heading error / lane index.

Subscribes:  /camera/image_raw (sensor_msgs/Image), /camera/camera_info
Publishes:   /lane/offset        std_msgs/Float32  [m]   + = robot LEFT of lane centre
             /lane/heading_error std_msgs/Float32  [rad] + = robot rotated LEFT (CCW)
             /lane/detected      std_msgs/Bool
             /lane/index         std_msgs/Int8     0 = right lane, 1 = left lane
             /lane/debug_image   sensor_msgs/Image (bird's-eye view with detections)
"""
import os

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import Float32, Bool, Int8
from cv_bridge import CvBridge

from auto_robot_perception.lane_detector import LaneDetector
from auto_robot_perception.undistort import FisheyeUndistorter


class LaneDetectionNode(Node):

    def __init__(self):
        super().__init__('lane_detection')
        p = self.declare_parameter
        # camera mounting (must match the robot / real car)
        p('hfov', 1.639)
        p('cam_x', 0.188)
        p('cam_height', 0.119)
        p('cam_pitch', 0.698)
        # bird's-eye area and track
        p('bev_x_min', 0.30)
        p('bev_x_max', 1.00)
        p('bev_y_half', 0.50)
        p('bev_res', 0.005)
        p('lane_width', 0.40)
        # thresholds
        p('dark_thresh', 90)
        p('adaptive_c', 25)
        p('min_line_pixels', 60)
        p('min_contrast', 0.25)      # tape vs floor, x floor brightness
        p('max_line_width', 0.045)   # m, wider dark patches are not tape
        p('min_line_length', 0.25)   # m, to accept a lane that was not seen before
        # lanes
        p('initial_lane', 0)
        p('num_lanes', 2)
        # output smoothing (0 = none, close to 1 = heavy)
        p('smoothing', 0.5)
        p('publish_debug', True)
        # fisheye lens calibration (from calibrate_fisheye.py):
        #   ''        = no undistortion (default - correct for the Gazebo camera)
        #   'package' = config/fisheye_calibration.yaml installed with this package
        #   any other = full path to a calibration .yaml
        p('calibration_file', '')
        p('undistort_zoom', 0.8)

        g = lambda n: self.get_parameter(n).value
        self.det = LaneDetector(
            hfov=g('hfov'), cam_x=g('cam_x'), cam_height=g('cam_height'),
            cam_pitch=g('cam_pitch'), bev_x_min=g('bev_x_min'), bev_x_max=g('bev_x_max'),
            bev_y_half=g('bev_y_half'), bev_res=g('bev_res'), lane_width=g('lane_width'),
            dark_thresh=g('dark_thresh'), adaptive_c=g('adaptive_c'),
            min_line_pixels=g('min_line_pixels'), initial_lane=g('initial_lane'),
            num_lanes=g('num_lanes'), min_contrast=g('min_contrast'),
            max_line_width=g('max_line_width'), min_line_length=g('min_line_length'))
        self.alpha = float(g('smoothing'))
        self.publish_debug = bool(g('publish_debug'))
        self.cam_ready = False
        self.undistort = None
        self._load_calibration()
        self.f_off = None
        self.f_hdg = None
        self.last_lane = g('initial_lane')

        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.pub_off = self.create_publisher(Float32, '/lane/offset', 10)
        self.pub_hdg = self.create_publisher(Float32, '/lane/heading_error', 10)
        self.pub_det = self.create_publisher(Bool, '/lane/detected', 10)
        self.pub_idx = self.create_publisher(Int8, '/lane/index', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug_image', 1)
        # small JPEG version for viewing over Wi-Fi (much lighter than the raw image)
        self.pub_dbg_c = self.create_publisher(CompressedImage, '/lane/debug_image/compressed', 1)
        self.get_logger().info('Lane detection started (waiting for camera_info...)')

    def _load_calibration(self):
        g = lambda n: self.get_parameter(n).value
        path = g('calibration_file')
        if not path:
            return                                   # simulation: images are already ideal
        if path == 'package':
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('auto_robot_perception'),
                                'config', 'fisheye_calibration.yaml')
        if not os.path.exists(path):
            raise FileNotFoundError(f'calibration_file not found: {path}')
        self.undistort = FisheyeUndistorter(path, zoom=float(g('undistort_zoom')))
        w, h = self.undistort.size
        # The straightened image is an ideal pinhole camera with matrix K_new
        self.det.set_camera(w, h, self.undistort.hfov, self.undistort.K_new,
                            g('cam_x'), g('cam_height'), g('cam_pitch'))
        self.cam_ready = True
        self.get_logger().info(
            f'Fisheye calibration loaded: {path} ({w}x{h}), straightened hfov '
            f'{self.undistort.hfov:.3f} rad ({self.undistort.hfov * 57.2958:.0f} deg)')

    def on_info(self, msg):
        if self.cam_ready:
            return
        if msg.width == 0 or msg.height == 0:
            # e.g. camera_ros without a calibration file publishes an empty CameraInfo:
            # take the size from the first image and the lens from the 'hfov' parameter
            if not getattr(self, '_info_empty', False):
                self._info_empty = True
                self.get_logger().warn('camera_info is empty - using image size + hfov parameter')
            return
        g = lambda n: self.get_parameter(n).value
        K = [msg.k[0:3], msg.k[3:6], msg.k[6:9]]
        self.det.set_camera(msg.width, msg.height, g('hfov'), K if msg.k[0] > 0 else None,
                            g('cam_x'), g('cam_height'), g('cam_pitch'))
        self.cam_ready = True
        self.get_logger().info(f'Camera info received: {msg.width}x{msg.height}, fx={msg.k[0]:.1f}')

    def on_image(self, msg):
        if not self.cam_ready and getattr(self, '_info_empty', False):
            g = lambda n: self.get_parameter(n).value
            self.det.set_camera(msg.width, msg.height, g('hfov'), None,
                                g('cam_x'), g('cam_height'), g('cam_pitch'))
            self.cam_ready = True
            self.get_logger().info(f'Camera set from image: {msg.width}x{msg.height}, hfov={g("hfov")}')
        if not self.cam_ready:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.undistort is not None:
            try:
                frame = self.undistort(frame)
            except ValueError as e:
                self.get_logger().error(str(e), throttle_duration_sec=5.0)
                return
        r = self.det.process(frame)

        if r['detected']:
            # restart the filter when the lane changes (offset jumps by a lane width)
            if self.f_off is None or r['lane_index'] != self.last_lane:
                self.f_off, self.f_hdg = r['offset'], r['heading_error']
            else:
                a = self.alpha
                self.f_off = a * self.f_off + (1 - a) * r['offset']
                self.f_hdg = a * self.f_hdg + (1 - a) * r['heading_error']
            self.last_lane = r['lane_index']
            self.pub_off.publish(Float32(data=float(self.f_off)))
            self.pub_hdg.publish(Float32(data=float(self.f_hdg)))
        self.pub_det.publish(Bool(data=bool(r['detected'])))
        self.pub_idx.publish(Int8(data=int(r['lane_index'])))

        want_raw = self.pub_dbg.get_subscription_count() > 0
        want_jpg = self.pub_dbg_c.get_subscription_count() > 0
        if self.publish_debug and (want_raw or want_jpg):
            vis = self.det.debug_image(r)
            if want_raw:
                dbg = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
                dbg.header = msg.header
                self.pub_dbg.publish(dbg)
            if want_jpg:
                c = CompressedImage()
                c.header = msg.header
                c.format = 'jpeg'
                c.data = cv2.imencode('.jpg', vis, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
                self.pub_dbg_c.publish(c)


def main():
    rclpy.init()
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
