from cv_bridge import CvBridge
import cv2
import numpy as np
#from open3d.io import read_point_cloud
#from open3d.geometry import OrientedBoundingBox
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
import time

def remove_undesired_objects (image):
    # Source - https://stackoverflow.com/a/47057324
    # Posted by Sunreef
    # Retrieved 2026-12-09, License - CC BY-SA 3.0

    image = image.astype('uint8')
    nb_components, output, stats, centroids = cv2.connectedComponentsWithStats(image, connectivity=4)
    sizes = stats[:, -1]

    max_label = 1
    max_size = sizes[1]
    for i in range(2, nb_components):
        if sizes[i] > max_size:
            max_label = i
            max_size = sizes[i]

    img2 = np.zeros(output.shape)
    img2[output == max_label] = True
    img2[output != max_label] = False
    
    return img2.astype(np.uint8)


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
			#topic="/camera/camera/aligned_depth_to_color/image_raw",
			topic="/camera/camera/color/image_raw",
			#topic="/camera/camera/depth/color/points",
			callback=self.subscriber_callback,
			qos_profile=1)

		self.subscriber_depth = self.create_subscription(
			msg_type=Image,
			#topic="/camera/camera/depth/image_rect_raw",
			topic = "/camera/camera/aligned_depth_to_color/image_raw",
			callback=self.depth_callback,
			qos_profile=1
		)

		#self.subscriber = self.create_subscription(
		#	msg_type=PointCloud2,
		#	topic="/camera/camera/depth/color/points",
		
		#)

		#self.new_depth_image = None

		#self.subscriber = self.create_subscription(

		#/color/points
		#print("HI")

		self.bridge = CvBridge()

		self.image_red = self.read_image("./src/object_detection/object_detection/images/IMG_2857.jpeg")

		# SIFT detector
		
		self.sift = cv2.SIFT_create()

		# Get red image keypoints of cube
		self.red_keypoints, self.red_descriptors = self.sift.detectAndCompute(self.image_red, None)

		# BLOB DETECTOR
#		self.params = cv2.SimpleBlobDetector_Params()
#
#		self.params.minThreshold = 10
#		self.params.maxThreshold = 200

#		self.params.filterByArea = True
#		self.params.minArea = 60

#		self.detector = cv2.SimpleBlobDetector_create(self.params)

		self.colour_image_mask = None

	def depth_callback(self, msg: Image) -> None:

		# Convert to depth image
		depth_image_raw = self.bridge.imgmsg_to_cv2(msg, "passthrough")

		while self.colour_image_mask is None:

			time.sleep(0.01)	

		#print(self.colour_image_mask.shape, depth_image_raw.shape)

		#print(np.argwhere(colour_image_mask.shape))

		# print(cv_image_raw.shape)

		#print(cv_image_raw[300][300])

		#edges = cv2.Canny()

		mask = self.colour_image_mask

		#left_index = mask[:, :, 0].argmin()

		#leftmost = tuple(mask[mask[:, 0].argmin()][0])
		#rightmost = tuple(mask[mask[:, :, 0].argmax()][0])
		#topmost = tuple(mask[mask[:, :, 1].argmin()][0])
		#bottommost = tuple(mask[mask[:, :, 1].argmax()][0])

		print(leftmost)

		#print(leftmost, rightmost, topmost, bottommost)


		self.colour_image_mask = None

	def subscriber_callback(self, msg: Image) -> None:

		#print("HI")
		#detected_corners = np.zeros_like()

#		print(type(msg))
#		print(len(msg))

		#print(np.array(msg.data).shape)
		#print(msg.row_step)
		#print(msg.height, msg.width)

		try:

			cv_image_raw = self.bridge.imgmsg_to_cv2(msg, "bgr8")

		#	print("HI")

			#print(cv_image_raw.shape)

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
			cv_image_red_mask = cv2.inRange(cv_image, low_red, high_red)

			self.colour_image_mask = cv_image_red_mask

			#Take only largest connected component (assume this is block)
			
			# NEED TO DO THIS

			
			cv_image_red_mask = remove_undesired_objects(cv_image_red_mask)

			#print("HI")

			cv_image_red = cv2.bitwise_and(cv_image_raw, cv_image_raw, mask=cv_image_red_mask)

			#dst = cv2.cornerHarris(cv2.cvtColor(cv_image_red, cv2.COLOR_BGR2GRAY), 2, 3, 0.04)
			#blank = np.zeros_like(cv2.cvtColor(cv_image_red, cv2.COLOR_BGR2GRAY), dtype=np.uint8)
			#blank[dst>0.01*dst.max()] = 255
			#cv2.imshow("Corners", blank)

			#cv2.imshow("edges", cv2.Canny(cv_image_red, threshold1=0, threshold2=6))

			contours, hierarchy = cv2.findContours(image=cv_image_red_mask, mode=cv2.RETR_TREE, method=cv2.CHAIN_APPROX_NONE)

			contours = max(contours, key = cv2.contourArea)

			image_copy = cv_image_red.copy()

			if len(contours) != 0:

				cv2.drawContours(image_copy, contours=contours, contourIdx=-1, color=(0, 255,0), thickness=2, lineType=cv2.LINE_AA)

			cv2.imshow("New Image", image_copy)


#			print("hi")

			#line_image = np.zeros_like(cv_image_red)

			_, _, gray = cv2.split(cv_image_red)

			print(np.min(gray), np.max(gray))

			edges = cv2.Canny(gray, 10, 200)
			
			lines = cv2.HoughLinesP(edges, 1, np.pi/180, 50, minLineLength=10, maxLineGap=400)

			line_image = cv_image_red_mask.copy()

			if lines is not None:

				for line in lines:
					x1, y1, x2, y2 = line[0]
					cv2.line(line_image, (x1, y1), (x2, y2), (255, 0, 0), 3)

			cv2.imshow("Lines", line_image)

#			print("hi")



			# cv2.imshow("Edges", cv2.Laplacian(cv_image_red, cv2.CV_64F, ksize=1))

			#cv2.imshow("Edges", cv2.Sobel(cv_image_red, cv2.CV_64F), 1, 0)

#			print(self.detector.detect(cv_image_red))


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

			# Declared for later
			#detected_corners = np.zeros_like(cv_image_all_colours)
			#new_image = np.zeros_like(cv_image_all_colours)







			# DETECTION BELOW WORKS WELL - BUT NEED TO CLEAN UP POINTS


			# DETECTION
			#keypoints, descriptors = self.sift.detectAndCompute(cv_image_red, None)

			#FLANN_INDEX_KDTREE = 1
			#index_params = dict(algorithm = FLANN_INDEX_KDTREE, trees=5)
			#search_params = dict(checks=50)

			#flann = cv2.FlannBasedMatcher(index_params, search_params)
			#matches = flann.knnMatch(self.red_descriptors, descriptors, k=2)

			#matchesMask = [[0, 0] for i in range(len(matches))]

			#good_matches = []

			#for i, (m, n) in enumerate(matches):
			#	if m.distance < 0.7 * n.distance:
			#		matchesMask[i] = [1, 0]
			#		good_matches.append(m)

			#draw_params = dict(matchColor = (0, 255, 0),
			#		   singlePointColor = (255, 0, 0),
			#		   matchesMask = matchesMask,
			#		   flags = cv2.DrawMatchesFlags_DEFAULT)

			# new_image = cv2.drawMatchesKnn(self.image_red, self.red_keypoints, cv_image, keypoints, matches, None, **draw_params)










			# LOCALISE OBJECT
			#obj = np.empty((len(good_matches), 2), dtype=np.float32)
			#scene = np.empty((len(good_matches), 2), dtype=np.float32)

			#for i in range(len(good_matches)):
			#	obj[i, 0] = self.red_keypoints[good_matches[i].queryIdx].pt[0]
			#	obj[i, 1] = self.red_keypoints[good_matches[i].queryIdx].pt[1]
			#	scene[i, 0] = keypoints[good_matches[i].trainIdx].pt[0]
			#	scene[i, 1] = keypoints[good_matches[i].trainIdx].pt[1]

			#H, _ = cv2.findHomography(obj, scene)



			#print("HOMOGRAPHY")
			#print(H)

			#red_cube_points = np.array([[2570, 2070], [2070, 1710], [1990, 2430], [2000, 2950], [2540, 2560], [1630, 2460]], dtype=np.float32)

			#red_cube_points = np.array([[1350, 2850], [730, 2440], [1940, 2430], [1330, 2070], [670, 1690], [1960, 1670], [1320, 1350]], dtype=np.float32)




			#points_in_image = cv2.warpPerspective(red_cube_points, H, dsize=(cv_image_red.shape[1], cv_image_red.shape[0]))

			#points_in_image = cv2.perspectiveTransform(red_cube_points, H)


			#detected_corners = np.zeros_like(cv_image_red)


			#print(detected_corners)

			#for p in red_cube_points:

				#print(p)

			#	new_point = cv2.perspectiveTransform(np.array([[p]], dtype=np.float32), H)

				#print(new_point[0][0][0])

				#print(new_point[0, 0, 0], new_point[0, 0, 1])

			#	cv2.circle(detected_corners, center=(np.uint8(new_point[0][0][1]), np.uint8(new_point[0][0][0])), radius=5, color=(255, 0, 0), thickness=-1)

			#print(points_in_image)

			#print(points_in_image.shape)

			#cv2.perspectiveTransform(, H)

			# print(H)

		except Exception as e:
			print(e)

#		cv2.imshow("Image Window Purple", cv_image_purple)
		cv2.imshow("Image Window Red", cv_image_red)
#		cv2.imshow("Image Window Green", cv_image_green)
#		cv2.imshow("All Colours", cv_image)
#		cv2.imshow("Detected Corners", detected_corners)


#		if new_image.size != 0:
#			cv2.imshow("Feature Matching", new_image)
#			cv2.imshow("Detected Corners", detected_corners)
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

