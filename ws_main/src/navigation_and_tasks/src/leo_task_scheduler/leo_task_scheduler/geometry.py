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


def disc_points(cx, cy, radius, spacing):
    """Points on a square grid (`spacing` apart) covering the disc of `radius` round (cx, cy);
    always includes the centre. Used to mark an object the lidar cannot see as an obstacle."""
    if radius < 0 or spacing <= 0:
        raise ValueError('radius must be >= 0 and spacing > 0')
    n = int(radius / spacing)
    return [(cx + i * spacing, cy + j * spacing)
            for i in range(-n, n + 1) for j in range(-n, n + 1)
            if (i * i + j * j) * spacing * spacing <= radius * radius + 1e-12]


def surface_to_centre(x, y, z, offset):
    """Move a point seen on an object's surface to its centre: `offset` further along the
    line of sight from the frame origin (the camera, or the robot centre for base_link).

    A camera measures the near side of an object: for a bin the front wall, about half a bin
    width before its centre.
    """
    r = (x * x + y * y + z * z) ** 0.5
    if offset == 0.0 or r < 1e-6:
        return x, y, z
    k = (r + offset) / r
    return x * k, y * k, z * k
