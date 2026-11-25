import json
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class DetectedObjPoseNode(Node):

    def __init__(self) -> None:
        super().__init__("detected_obj_pose")

        # Node parameters
        self.declare_parameter("show_window", True)
        self.declare_parameter("min_area", 600)

        self.bridge = CvBridge()
        self.latest_depth = None
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        # Subscribers for RealSense RGB, aligned depth, and camera intrinsics
        self.create_subscription(
            Image,
            "/camera/camera/color/image_raw",
            self.color_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            "/camera/camera/aligned_depth_to_color/image_raw",
            self.depth_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            "/camera/camera/color/camera_info",
            self.info_callback,
            qos_profile_sensor_data,
        )

        # Publishers
        # 1. Full JSON list of all detected 3D objects sorted by nearest distance
        self.objects_list_pub = self.create_publisher(String, "/detected_objects_list", 10)
        # 2. 3D coordinates of the single nearest object for quick monitoring / manipulator direct use
        self.nearest_coords_pub = self.create_publisher(Point, "/mycobot/target_coords", 10)

        self.get_logger().info(
            "Node 'detected_obj_pose' active! Publishing 3D objects to /detected_objects_list"
        )

    def info_callback(self, msg: CameraInfo) -> None:
        if self.fx is None:
            # Camera intrinsic matrix K: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
            self.fx = msg.k[0]
            self.cx = msg.k[2]
            self.fy = msg.k[4]
            self.cy = msg.k[5]
            self.get_logger().info(
                f"Intrinsics loaded: fx={self.fx:.1f}, fy={self.fy:.1f}, cx={self.cx:.1f}, cy={self.cy:.1f}"
            )

    def depth_callback(self, msg: Image) -> None:
        try:
            # RealSense aligned depth image is encoded in 16UC1 (millimeters)
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as e:
            self.get_logger().error(f"Depth conversion error: {e}")

    def get_3d_point(self, u: int, v: int):
        if self.latest_depth is None or self.fx is None:
            return None

        h, w = self.latest_depth.shape
        if not (0 <= u < w and 0 <= v < h):
            return None

        # Sample a 5x5 patch around (u, v) to filter zero-depth noise
        u_min, u_max = max(0, u - 2), min(w, u + 3)
        v_min, v_max = max(0, v - 2), min(h, v + 3)
        patch = self.latest_depth[v_min:v_max, u_min:u_max]
        valid_depths = patch[patch > 0]

        if valid_depths.size == 0:
            return None

        # Convert depth from millimeters to meters
        z_m = float(np.median(valid_depths)) / 1000.0
        if z_m <= 0.05 or z_m > 3.0:
            return None

        # Back-project 2D pixel (u, v, z) to 3D camera optical frame coordinates (meters)
        x_m = (u - self.cx) * z_m / self.fx
        y_m = (v - self.cy) * z_m / self.fy
        return (round(x_m, 4), round(y_m, 4), round(z_m, 4))

    def color_callback(self, msg: Image) -> None:
        try:
            cv_image_raw = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            annotated = cv_image_raw.copy()

            # Median blur to remove noise (from colour.py) and convert BGR to HSV
            blurred = cv2.medianBlur(cv_image_raw, 7)
            cv_image = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

            # Colour segmentation masks (merged & refined from colour.py)
            # 1. Purple block
            low_purple = np.uint8([110, 50, 50])
            high_purple = np.uint8([145, 255, 255])
            mask_purple = cv2.inRange(cv_image, low_purple, high_purple)

            # 2. Red cube (wraps around 0 and 180 in OpenCV HSV)
            mask_red_low = cv2.inRange(cv_image, np.uint8([0, 60, 50]), np.uint8([10, 255, 255]))
            mask_red_high = cv2.inRange(cv_image, np.uint8([170, 60, 50]), np.uint8([180, 255, 255]))
            mask_red = cv2.bitwise_or(mask_red_low, mask_red_high)

            # 3. Green cuboid
            low_green = np.uint8([40, 50, 50])
            high_green = np.uint8([85, 255, 255])
            mask_green = cv2.inRange(cv_image, low_green, high_green)

            masks = {
                "purple": mask_purple,
                "red": mask_red,
                "green": mask_green,
            }
            box_colors = {
                "purple": (255, 0, 255),
                "red": (0, 0, 255),
                "green": (0, 255, 0),
            }

            min_area = self.get_parameter("min_area").get_parameter_value().integer_value
            detected_objects = []
            obj_id = 1

            # Extract all valid contours across all colours (supports multiple objects)
            for colour_name, mask in masks.items():
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                for cnt in contours:
                    area = cv2.contourArea(cnt)
                    if area < min_area:
                        continue

                    x, y, w, h = cv2.boundingRect(cnt)
                    u, v = x + w // 2, y + h // 2
                    pt_3d = self.get_3d_point(u, v)

                    cv2.rectangle(annotated, (x, y), (x + w, y + h), box_colors[colour_name], 2)
                    cv2.circle(annotated, (u, v), 4, (255, 255, 255), -1)

                    if pt_3d is not None:
                        xm, ym, zm = pt_3d
                        dist_m = round(float(np.sqrt(xm**2 + ym**2 + zm**2)), 4)

                        detected_objects.append({
                            "id": obj_id,
                            "colour": colour_name,
                            "u": int(u),
                            "v": int(v),
                            "x": xm,
                            "y": ym,
                            "z": zm,
                            "distance": dist_m,
                            "area": round(float(area), 1),
                        })
                        label = f"#{obj_id} {colour_name} ({xm:.2f},{ym:.2f},{zm:.2f})m"
                        obj_id += 1
                    else:
                        label = f"{colour_name} (depth N/A)"

                    cv2.putText(
                        annotated, label, (x, max(20, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_colors[colour_name], 2
                    )

            # Sort detected objects strictly by nearest 3D distance
            detected_objects.sort(key=lambda item: item["distance"])

            # Publish complete sorted list to /detected_objects_list
            list_msg = String()
            list_msg.data = json.dumps({
                "frame_id": msg.header.frame_id,
                "count": len(detected_objects),
                "objects": detected_objects,
            })
            self.objects_list_pub.publish(list_msg)

            # Publish nearest object 3D coordinates to /mycobot/target_coords
            if detected_objects:
                nearest = detected_objects[0]
                self.nearest_coords_pub.publish(
                    Point(x=nearest["x"], y=nearest["y"], z=nearest["z"])
                )

            if self.get_parameter("show_window").get_parameter_value().bool_value:
                cv2.imshow("detected_obj_pose", annotated)
                cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f"Error processing frame: {e}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DetectedObjPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()