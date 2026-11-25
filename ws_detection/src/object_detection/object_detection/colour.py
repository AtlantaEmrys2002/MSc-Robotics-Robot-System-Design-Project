from cv_bridge import CvBridge
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image


class SubscriberNode(Node):

	def __init__(self) -> None:
		super().__init__("subscriber_node")
		self.subscriber = self.create_subscription(
			msg_type=Image,
			topic="/camera/camera/color/image_raw",
			callback=self.subscriber_callback,
			qos_profile=1)
		self.bridge = CvBridge()

	def subscriber_callback(self, msg: Image) -> None:
		try:
			cv_image_raw = self.bridge.imgmsg_to_cv2(msg, "bgr8")

			# Convert from BGR to HSV
			cv_image = cv2.cvtColor(cv_image_raw, cv2.COLOR_BGR2HSV)

			# DETECTING PURPLE BLOCK
			low_purple = np.uint8([110, 20, 20])
			high_purple = np.uint8([140, 255, 255])
			cv_image_purple = cv2.inRange(cv_image, low_purple, high_purple)
			cv_image_purple = cv2.bitwise_and(cv_image_raw, cv_image_raw, mask=cv_image_purple)

			# DETECTING RED CUBE
			low_red = np.uint8([0, 20, 20])
			high_red = np.uint8([6, 255, 255])
			cv_image_red = cv2.inRange(cv_image, low_red, high_red)
			cv_image_red = cv2.bitwise_and(cv_image_raw, cv_image_raw, mask=cv_image_red)

			# DETECTING GREEN CUBOID
			low_green = np.uint8([60, 20, 20])
			high_green = np.uint8([80, 255, 255])
			cv_image_green = cv2.inRange(cv_image, low_green, high_green)
			cv_image_green = cv2.bitwise_and(cv_image_raw, cv_image_raw, mask=cv_image_green)

			# ALL COLOURS
			mask = np.logical_or(np.logical_or(cv_image_purple, cv_image_green), cv_image_red) 

			cv_image_all_colours = np.where(mask, cv_image_raw, 0)

			# BLUR TO REMOVE NOISE
			cv_image_all_colours = cv2.medianBlur(cv_image_all_colours, 7)

		except Exception as e:
			print(e)

		cv2.imshow("Image Window Purple", cv_image_purple)
		cv2.imshow("Image Window Red", cv_image_red)
		cv2.imshow("Image Window Green", cv_image_green)
		cv2.imshow("All Colours", cv_image_all_colours)
		cv2.waitKey(3)


def main(args: list[str] | None = None) -> None:
	try:
		rclpy.init(args=args)
		subscriber_node = SubscriberNode()
		rclpy.spin(subscriber_node)
	except (KeyboardInterrupt, ExternalShutdownException):
		pass
	except Exception as e:
		print(e)
	cv2.destroyAllWindows()


if __name__ == "__main__":
	main()

