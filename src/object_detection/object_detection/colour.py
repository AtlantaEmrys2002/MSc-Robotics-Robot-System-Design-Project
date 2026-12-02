from cv_bridge import CvBridge
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image


class SubscriberNode(Node):

	def read_image(self, file_name: str):

		# Read image from file
		raw_image = cv2.resize(cv2.imread(file_name, cv2.IMREAD_COLOR), (403, 302))

		# Convert to HSV colour
		hsv_image = cv2.cvtColor(raw_image, cv2.COLOR_BGR2HSV)

		return hsv_image

	def __init__(self) -> None:
		super().__init__("subscriber_node")
		self.subscriber = self.create_subscription(
			msg_type=Image,
			topic="/camera/camera/color/image_raw",
			callback=self.subscriber_callback,
			qos_profile=1)
		self.bridge = CvBridge()

		self.image_red = self.read_image("./src/object_detection/object_detection/images/Red_2.jpeg")

		# SIFT detector
		
		self.sift = cv2.SIFT_create()

		# Get red image keypoints of cube
		self.red_keypoints, self.red_descriptors = self.sift.detectAndCompute(self.image_red, None)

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

			# DETECTION
			keypoints, descriptors = self.sift.detectAndCompute(cv_image_all_colours, None)

			FLANN_INDEX_KDTREE = 1
			index_params = dict(algorithm = FLANN_INDEX_KDTREE, trees=5)
			search_params = dict(checks=50)

			flann = cv2.FlannBasedMatcher(index_params, search_params)
			matches = flann.knnMatch(self.red_descriptors, descriptors, k=2)

			matchesMask = [[0, 0] for i in range(len(matches))]

			good_matches = []

			for i, (m, n) in enumerate(matches):
				if m.distance < 0.7 * n.distance:
					matchesMask[i] = [1, 0]
					good_matches.append(m)

			draw_params = dict(matchColor = (0, 255, 0),
					   singlePointColor = (255, 0, 0),
					   matchesMask = matchesMask,
					   flags = cv2.DrawMatchesFlags_DEFAULT)

			new_image = cv2.drawMatchesKnn(self.image_red, self.red_keypoints, cv_image, keypoints, matches, None, **draw_params)

			# LOCALISE OBJECT
			obj = np.empty((len(good_matches), 2), dtype=np.float32)
			scene = np.empty((len(good_matches), 2), dtype=np.float32)

			for i in range(len(good_matches)):
				obj[i, 0] = self.red_keypoints[good_matches[i].queryIdx].pt[0]
				obj[i, 1] = self.red_keypoints[good_matches[i].queryIdx].pt[1]
				scene[i, 0] = keypoints[good_matches[i].trainIdx].pt[0]
				scene[i, 1] = keypoints[good_matches[i].trainIdx].pt[1]

			H, _ = cv2.findHomography(obj, scene)

			cv2.perspectiveTransform(, H)

		except Exception as e:
			print(e)

		cv2.imshow("Image Window Purple", cv_image_purple)
		cv2.imshow("Image Window Red", cv_image_red)
		cv2.imshow("Image Window Green", cv_image_green)
		cv2.imshow("All Colours", cv_image)
		if new_image.size != 0:
			cv2.imshow("Feature Matching", new_image)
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

