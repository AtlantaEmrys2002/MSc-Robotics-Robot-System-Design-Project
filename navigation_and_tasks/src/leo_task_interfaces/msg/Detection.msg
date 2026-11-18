# One object recognised by perception (Millicent's format).
#   {color: {h, s, v}, position: {x, y, z}, type: "..."}
# The frame and capture time are in the enclosing DetectionArray header.

# Measured colour. Colours are not known in advance: the perception bridge groups
# blocks and bins with similar hue, and a block goes to the bin of the same group.
leo_task_interfaces/HSV color
# Position relative to the centre of the robot [m], in DetectionArray.header.frame_id
# (default base_link: x forward, y left, z up, REP 103).
geometry_msgs/Point position
# Shape of the object: "Pyramid", "Cuboid", "Cube", "Sphere" for blocks.
# Bins use the type(s) listed in perception_bridge.yaml `bin_types` (default "Bin").
string type
