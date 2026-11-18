# All objects recognised in one camera frame (may be empty).
# header.frame_id: frame of the positions (default base_link, "centre of the robot").
# header.stamp: capture time of the image. Needed to place the objects correctly while
#               the robot is moving; if left at zero, the bridge uses the receive time.
std_msgs/Header header
leo_task_interfaces/Detection[] detections
