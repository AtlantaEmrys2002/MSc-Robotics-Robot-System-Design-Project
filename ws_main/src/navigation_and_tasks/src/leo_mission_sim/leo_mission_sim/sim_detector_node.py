"""ROS 2 node: simulated colour detector -> /perception/detections.

SIMULATION ONLY (see detect.py). Publishes the team's detection format, like the real
perception will:

  sub  /camera/image         sensor_msgs/Image (rgb8)      Gazebo RGB-D camera
  sub  /camera/depth_image   sensor_msgs/Image (32FC1, m)  same sensor, aligned
  sub  /camera/camera_info   sensor_msgs/CameraInfo
  pub  /perception/detections  leo_task_interfaces/DetectionArray
       header = the image header (capture time, camera_color_optical_frame), positions in
       that frame; the perception bridge transforms them with TF at the capture time.
"""
import rclpy
from geometry_msgs.msg import Point
from leo_task_interfaces.msg import HSV, Detection, DetectionArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .detect import DetectorConfig, find_objects, image_to_array


class SimDetector(Node):
    """ROS 2 node 'sim_detector'."""

    def __init__(self):
        """Declare parameters and create subscriptions and the publisher."""
        super().__init__('sim_detector')
        p = self.declare_parameter
        self.cfg = DetectorConfig(
            min_saturation=int(p('min_saturation', 100).value),
            min_value=int(p('min_value', 50).value),
            min_area_px=int(p('min_area_px', 30).value),
            max_range_m=float(p('max_range_m', 3.0).value),
            bin_min_size_m=float(p('bin_min_size_m', 0.12).value))
        self.period = 1.0 / float(p('rate_hz', 5.0).value)
        self.depth = None
        self.info = None
        self.last = None
        self.pub = self.create_publisher(
            DetectionArray, p('detections_topic', '/perception/detections').value, 10)
        self.create_subscription(Image, p('image_topic', '/camera/image').value,
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(Image, p('depth_topic', '/camera/depth_image').value,
                                 self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('info_topic', '/camera/camera_info').value,
                                 self.on_info, qos_profile_sensor_data)
        self.get_logger().info('SIM detector (red / green / blue) ready')

    def on_info(self, msg):
        """Store the camera intrinsics."""
        self.info = msg

    def on_depth(self, msg):
        """Store the latest depth image (metres)."""
        self.depth = msg

    def on_image(self, msg):
        """Detect objects in an RGB image (rate limited) and publish them."""
        if self.depth is None or self.info is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and stamp - self.last < self.period:
            return
        self.last = stamp
        try:
            rgb = image_to_array(msg)
            depth = image_to_array(self.depth)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        if depth.shape[:2] != rgb.shape[:2]:
            self.get_logger().warning('RGB and depth sizes differ', throttle_duration_sec=5.0)
            return
        k = self.info.k
        found = find_objects(rgb, depth, k[0], k[4], k[2], k[5], self.cfg)
        out = DetectionArray()
        out.header = msg.header      # capture time + camera_color_optical_frame
        for f in found:
            det = Detection()
            det.color = HSV(h=float(f.hsv[0]), s=float(f.hsv[1]), v=float(f.hsv[2]))
            det.position = Point(x=float(f.xyz[0]), y=float(f.xyz[1]), z=float(f.xyz[2]))
            det.type = f.kind
            out.detections.append(det)
        self.pub.publish(out)


def main(args=None):
    """Entry point."""
    rclpy.init(args=args)
    node = SimDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
