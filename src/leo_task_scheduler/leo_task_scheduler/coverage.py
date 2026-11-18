"""Camera coverage for object search (RQ4.1.1).

Why: the lidar (RPLIDAR A2M12, up to 12 m) maps the arena long before the camera, which
only recognises blocks within a few metres, has looked everywhere. Exploring until the
lidar map has no frontier would end the search with blocks still unseen.

So the explorer searches a "coverage view" of the SLAM map: free cells that the camera
has not yet looked at (within `range_m`, inside the field of view, with line of sight)
are treated as unknown. Frontier exploration then drives to the edge of the area the
camera has covered, facing the uncovered side, until every reachable free cell has been
seen by the camera.

Covered cells are stored in world coordinates, so SLAM map growth or origin changes do
not lose them.
"""
from math import cos, pi, radians, sin

from .frontier_exploration import UNKNOWN, Grid


class CameraCoverage:
    """Record of the map cells the detection camera has looked at (RQ4.1.1).

    Covered cells are stored by world-coordinate keys, so SLAM map growth or origin
    changes do not lose them.
    """
    def __init__(self, range_m=2.0, fov_deg=80.0, robot_radius_m=0.25,
                 free_threshold=20, obstacle_threshold=65):
        """@param range_m             Distance up to which the camera recognises blocks (m).
        @param fov_deg             Horizontal field of view of the camera (degrees).
        @param robot_radius_m      Area around the robot always counted as seen.
        @param free_threshold      Highest occupancy value treated as free.
        @param obstacle_threshold  Occupancy value from which a cell blocks the line of sight.
        @throws ValueError for a non-positive range, an invalid field of view or a negative radius.
        """
        if range_m <= 0 or not 0 < fov_deg <= 360 or robot_radius_m < 0:
            raise ValueError('Invalid camera coverage parameters')
        self.range = range_m
        self.fov = radians(fov_deg)
        self.robot_radius = robot_radius_m
        self.free_threshold = free_threshold
        self.obstacle_threshold = obstacle_threshold
        self.covered = set()  # integer keys of covered cell centres (see key())
        self.resolution = None
        self.phase = (0.0, 0.0)

    def key(self, x, y):
        # Cell centres lie at (k + phase + 0.5) * res, so this is an exact integer for a
        # centre. (Plain round(x / res) put two neighbouring centres on one key whenever
        # x / res ended in .5: round-half-to-even merged cells and overstated coverage.)
        """Integer key of the map cell centred at world point (x, y)."""
        return (round(x / self.resolution - self.phase[0] - 0.5),
                round(y / self.resolution - self.phase[1] - 0.5))

    def observe(self, grid: Grid, x, y, yaw):
        """Mark what the camera sees from pose (x, y, yaw) on the current map."""
        if self.resolution is None or abs(self.resolution - grid.resolution) > 1e-9:
            self.resolution = grid.resolution
            self.phase = ((grid.origin_x / grid.resolution) % 1.0,
                          (grid.origin_y / grid.resolution) % 1.0)
            self.covered.clear()
        res = grid.resolution
        # The robot's own footprint cannot hide a block.
        steps = int(self.robot_radius / res) + 1
        for dy in range(-steps, steps + 1):
            for dx in range(-steps, steps + 1):
                if (dx * dx + dy * dy) * res * res <= (self.robot_radius + res) ** 2:
                    self.covered.add(self.key(x + dx * res, y + dy * res))
        # Ray casting inside the field of view; stop at obstacles.
        rays = max(8, int(self.fov * self.range / (res / 2)))
        for k in range(rays + 1):
            angle = yaw - self.fov / 2 + self.fov * k / rays if self.fov < 2 * pi \
                else 2 * pi * k / rays
            r = 0.0
            while r <= self.range:
                px, py = x + r * cos(angle), y + r * sin(angle)
                cx, cy = grid.cell(px, py)
                if not grid.in_bounds(cx, cy):
                    break
                value = grid.data[grid.index(cx, cy)]
                if value == UNKNOWN:
                    break  # cannot see into space the lidar has not mapped either
                cell_x, cell_y = grid.world(cx, cy)
                self.covered.add(self.key(cell_x, cell_y))
                if value >= self.obstacle_threshold:
                    break
                r += res / 2

    def search_view(self, grid: Grid):
        """Copy of the map in which free cells not yet covered by the camera are unknown."""
        if self.resolution is None:
            return grid
        data = list(grid.data)
        w = grid.width
        for i, value in enumerate(data):
            if 0 <= value <= self.free_threshold:
                cx, cy = i % w, i // w
                if self.key(*grid.world(cx, cy)) not in self.covered:
                    data[i] = UNKNOWN
        return Grid(grid.width, grid.height, grid.resolution, grid.origin_x,
                    grid.origin_y, tuple(data), grid.origin_yaw)

    def covered_fraction(self, grid: Grid):
        """Fraction (0-1) of the free cells of `grid` already seen by the camera."""
        free = [i for i, v in enumerate(grid.data) if 0 <= v <= self.free_threshold]
        if not free:
            return 0.0
        w = grid.width
        hits = sum(self.key(*grid.world(i % w, i // w)) in self.covered for i in free)
        return hits / len(free)
