"""Small ROS-independent geometry helpers shared by the nodes."""


def apply_transform(t, x, y, z):
    """Apply a geometry_msgs/Transform to a point (no tf2_geometry_msgs needed)."""
    q, p = t.rotation, t.translation
    # v' = q v q*  written out for a unit quaternion
    ix = q.w * x + q.y * z - q.z * y
    iy = q.w * y + q.z * x - q.x * z
    iz = q.w * z + q.x * y - q.y * x
    iw = -q.x * x - q.y * y - q.z * z
    rx = ix * q.w + iw * -q.x + iy * -q.z - iz * -q.y
    ry = iy * q.w + iw * -q.y + iz * -q.x - ix * -q.z
    rz = iz * q.w + iw * -q.z + ix * -q.y - iy * -q.x
    return rx + p.x, ry + p.y, rz + p.z
