"""Base parking ("approach") pose next to a block or bin (RQ1.2.1, RQ1.3.1).

RQ1.2.1 / RQ1.3.1: the robot must stop with the block (or the centre of the bin opening)
no more than 250 mm horizontally from the base of the manipulator.

The robot parks facing the object. With the arm base `arm_x` metres in front of the
base_footprint origin (on the centre line), the object-to-arm-base distance is
`standoff - arm_x`, where `standoff` is the distance from the base_footprint origin to the
object. We therefore try standoffs from `min_standoff_m` up to `arm_x + max_reach_m` and
keep the smallest one where the robot footprint (rectangle, rotated to the parking yaw)
lies entirely in known free space and clear of the object's own podium/bin
(`keepout_radius_m`, because a podium about as high as the robot base may be below the
lidar scan plane and missing from the map).

Among parking directions we prefer the one facing back towards the robot's current
position (shortest detour), then the others in order of angle.

If no pose satisfies the 250 mm limit, None is returned: the object is NOT reported,
because the arm could not reach it anyway (the reason is logged by the caller).
Pure Python, no ROS.
"""
from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin

from .frontier_exploration import Grid


@dataclass(frozen=True)
class ApproachConfig:
    """Robot and arm geometry used to plan a parking pose.

    @param length_m          Robot footprint length (m), same as nav2_params.yaml.
    @param width_m           Robot footprint width (m), including the stowed arm.
    @param padding_m         Footprint padding (m), same as the Nav2 footprint_padding.
    @param arm_x_m           Arm base distance ahead of base_footprint (m); to be measured.
    @param max_reach_m       Maximum object-to-arm-base distance (0.25 m, RQ1.2.1 / RQ1.3.1).
    @param keepout_radius_m  Radius around the object kept clear of the robot (podium or bin).
    @param standoff_step_m   Standoff search step (m).
    @param angle_step_deg    Approach-direction search step (degrees).
    @param free_threshold    Highest occupancy value still treated as free.
    """
    length_m: float = 0.425        # default only: perception_bridge.yaml has the measured 0.43
    width_m: float = 0.448
    padding_m: float = 0.02        # same as nav2 footprint_padding
    arm_x_m: float = 0.15          # MEASURE with Mitesha: arm base ahead of base_footprint
    max_reach_m: float = 0.25      # RQ1.2.1 / RQ1.3.1 limit
    keepout_radius_m: float = 0.15  # podium / bin half size around the object centre
    standoff_step_m: float = 0.02
    angle_step_deg: float = 15.0
    free_threshold: int = 20

    @property
    def min_standoff(self):
        # Robot front plus padding must stay outside the object's keep-out disc.
        """Smallest standoff: robot half-length plus padding plus the object's keep-out radius."""
        return self.length_m / 2 + self.padding_m + self.keepout_radius_m

    @property
    def max_standoff(self):
        """Largest standoff that keeps the object within max_reach_m of the arm base."""
        return self.arm_x_m + self.max_reach_m


@dataclass(frozen=True)
class Approach:
    """A planned parking pose (map frame) facing the object.

    @param x,y       Position of base_footprint (m).
    @param yaw       Heading towards the object (rad).
    @param standoff  Distance from base_footprint to the object centre (m).
    """
    x: float
    y: float
    yaw: float
    standoff: float

    def arm_distance(self, cfg):
        """Horizontal object-to-arm-base distance for this pose (m); at most max_reach_m."""
        return self.standoff - cfg.arm_x_m


def footprint_free(grid: Grid, x, y, yaw, cfg: ApproachConfig, target=None, avoid=()):
    """True if every map cell under the padded footprint is known free, and the footprint
    is clear of the target's keep-out disc and of every (x, y, radius) in `avoid`."""
    half_l = cfg.length_m / 2 + cfg.padding_m
    half_w = cfg.width_m / 2 + cfg.padding_m
    step = grid.resolution / 2
    c, s = cos(yaw), sin(yaw)
    nx = int(2 * half_l / step) + 1
    ny = int(2 * half_w / step) + 1
    for i in range(nx + 1):
        for j in range(ny + 1):
            lx = -half_l + 2 * half_l * i / nx
            ly = -half_w + 2 * half_w * j / ny
            px, py = x + lx * c - ly * s, y + lx * s + ly * c
            if target is not None and hypot(px - target[0], py - target[1]) < cfg.keepout_radius_m:
                return False
            if any(hypot(px - ax, py - ay) < ar for ax, ay, ar in avoid):
                return False
            cx, cy = grid.cell(px, py)
            if not grid.in_bounds(cx, cy):
                return False
            value = grid.data[grid.index(cx, cy)]
            if value < 0 or value > cfg.free_threshold:
                return False
    return True


def plan_approach(grid: Grid, target_xy, robot_xy, cfg: ApproachConfig = ApproachConfig(),
                  avoid=()):
    """Best parking pose facing target_xy, or None if RQ1.2.1/RQ1.3.1 cannot be met.

    @param avoid  [(x, y, radius)] of other objects that are not in the map (bins and
                  podiums lower than the lidar plane): the footprint stays clear of them.
    """
    tx, ty = target_xy
    if cfg.min_standoff > cfg.max_standoff:
        return None  # geometry alone breaks the 250 mm limit: arm mounted too far back
    towards_robot = atan2(robot_xy[1] - ty, robot_xy[0] - tx)
    n = max(1, int(round(360.0 / cfg.angle_step_deg)))
    order = sorted(range(n), key=lambda k: min(k, n - k))
    directions = [towards_robot + (k if k <= n // 2 else k - n) * 2 * pi / n for k in order]
    standoff = cfg.min_standoff
    while standoff <= cfg.max_standoff + 1e-9:
        for a in directions:
            x, y = tx + standoff * cos(a), ty + standoff * sin(a)
            yaw = atan2(ty - y, tx - x)  # face the object
            if footprint_free(grid, x, y, yaw, cfg, target_xy, avoid):
                return Approach(x, y, yaw, standoff)
        standoff += cfg.standoff_step_m
    return None
