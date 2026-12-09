# All poses must already be in the scheduler's configured global frame.
# object_id must be stable across repeated detections of the same object.
string object_id
# Colour group used to match the block with its bin (e.g. "hue_015").
string color
# Shape reported by perception ("Pyramid", "Cuboid", "Cube", "Sphere"); for the arm's grasp.
string shape
# Planar object reference pose; manipulation may re-detect to obtain a 3D grasp.
geometry_msgs/PoseStamped object_pose
# A feasible BASE parking pose for grasping, not the object's occupied location.
geometry_msgs/PoseStamped approach_pose
