"""Frontier exploration on a ROS OccupancyGrid-compatible array.

Pure Python and ROS-independent. An eligible frontier is a traversable known
free cell adjacent (4-connected) to an unknown cell. Goals are selected on
reachable known free cells, never in unknown/occupied space.

Ported from the feature/unknown-arena-fsm branch (PR #1), with fixes:
- Grid.cell() used sin(origin_y) instead of sin(origin_yaw) (wrong cell on rotated maps).
- Optional arena bounds, so that unknown space seen through the boundary nets is not
  explored (assumption: the robot must stay inside the netted test area, C1).
- Inflation uses precomputed disc offsets (real maps are 5 cm cells).
"""
from collections import deque
from dataclasses import dataclass
from math import ceil, cos, hypot, isfinite, sin, atan2

UNKNOWN = -1
NEIGHBORS4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
NEIGHBORS8 = NEIGHBORS4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: tuple
    origin_yaw: float = 0.0

    def __post_init__(self):
        if (self.width <= 0 or self.height <= 0 or
                not isfinite(self.resolution) or self.resolution <= 0 or
                not all(isfinite(v) for v in
                        (self.origin_x, self.origin_y, self.origin_yaw)) or
                len(self.data) != self.width * self.height):
            raise ValueError("Invalid occupancy grid metadata or cell count")
        if any(not isinstance(v, int) or v < -1 or v > 100
               for v in self.data):
            raise ValueError("Occupancy values must be integers in [-1, 100]")

    def index(self, x, y):
        return y * self.width + x

    def in_bounds(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height

    def world(self, x, y):
        a, b = (x + 0.5) * self.resolution, (y + 0.5) * self.resolution
        return (self.origin_x + a*cos(self.origin_yaw) - b*sin(self.origin_yaw),
                self.origin_y + a*sin(self.origin_yaw) + b*cos(self.origin_yaw))

    def cell(self, wx, wy):
        dx, dy = wx - self.origin_x, wy - self.origin_y
        x = (dx*cos(self.origin_yaw) + dy*sin(self.origin_yaw)) / self.resolution
        y = (-dx*sin(self.origin_yaw) + dy*cos(self.origin_yaw)) / self.resolution
        return int(x // 1), int(y // 1)


@dataclass(frozen=True)
class FrontierGoal:
    x: float
    y: float
    yaw: float
    size: int
    path_length_m: float


class FrontierExplorer:
    def __init__(self, *, free_threshold=20, obstacle_threshold=65,
                 robot_radius_m=0.25, min_frontier_cells=2, bounds=None):
        if not (0 <= free_threshold < obstacle_threshold <= 100):
            raise ValueError("Invalid occupancy thresholds")
        if robot_radius_m < 0 or min_frontier_cells < 1:
            raise ValueError("Invalid radius or cluster size")
        if bounds is not None:
            if len(bounds) != 4 or not all(isfinite(v) for v in bounds) \
                    or bounds[0] >= bounds[1] or bounds[2] >= bounds[3]:
                raise ValueError("bounds must be finite [x_min, x_max, y_min, y_max]")
            bounds = tuple(float(v) for v in bounds)
        self.free_threshold = free_threshold
        self.obstacle_threshold = obstacle_threshold
        self.robot_radius_m = robot_radius_m
        self.min_frontier_cells = min_frontier_cells
        self.bounds = bounds  # frontier goals outside this map-frame box are ignored
        self.blacklist = []  # (world_x, world_y, rejection_radius_m)
        # Why the last choose() returned None: 'no_frontier' (map fully explored as far as
        # reachable) or 'robot_not_free' (robot cell unknown/occupied: says nothing about
        # whether exploration is finished).
        self.last_reason = ''

    def inside_bounds(self, x, y):
        if self.bounds is None:
            return True
        x_min, x_max, y_min, y_max = self.bounds
        return x_min <= x <= x_max and y_min <= y <= y_max

    def blacklist_goal(self, x, y, radius_m=0.5):
        if radius_m <= 0:
            raise ValueError("Blacklist radius must be positive")
        self.blacklist.append((x, y, radius_m))

    def choose(self, grid: Grid, robot_x: float, robot_y: float):
        if not all(isfinite(v) for v in (robot_x, robot_y)):
            raise ValueError("Invalid robot location")
        w, h = grid.width, grid.height
        free = {i for i, v in enumerate(grid.data) if 0 <= v <= self.free_threshold}
        occupied = [(i % w, i // w) for i, v in enumerate(grid.data)
                    if v >= self.obstacle_threshold]
        # Inflate occupied AND uncertain cells at safety radius. Unknown cells
        # are not traversable, but keep frontier free cells adjacent to unknown.
        radius_cells = ceil(self.robot_radius_m / grid.resolution)
        blocked = set(i for i in range(w*h) if i not in free)
        if radius_cells:
            disc = [(dx, dy) for dy in range(-radius_cells, radius_cells + 1)
                    for dx in range(-radius_cells, radius_cells + 1)
                    if hypot(dx, dy) * grid.resolution <= self.robot_radius_m]
            for ox, oy in occupied:
                for dx, dy in disc:
                    nx, ny = ox + dx, oy + dy
                    if 0 <= nx < w and 0 <= ny < h:
                        blocked.add(ny * w + nx)
        traversable = free - blocked
        rx, ry = grid.cell(robot_x, robot_y)
        if not grid.in_bounds(rx, ry) or grid.index(rx, ry) not in free:
            self.last_reason = 'robot_not_free'
            return None
        start = grid.index(rx, ry)
        # Nav2 lets the robot pass closer to obstacles than robot_radius_m, so the robot
        # itself may stand inside the inflated zone. Free cells around it are then usable
        # as a way out; otherwise a robot next to a wall would see "no frontier".
        escape = ceil((self.robot_radius_m + 2 * grid.resolution) / grid.resolution)
        for dy in range(-escape, escape + 1):
            for dx in range(-escape, escape + 1):
                nx, ny = rx + dx, ry + dy
                if 0 <= nx < w and 0 <= ny < h and \
                        hypot(dx, dy) <= escape and ny * w + nx in free:
                    traversable.add(ny * w + nx)
        distances = {start: 0}
        queue = deque([start])
        while queue:
            node = queue.popleft()
            x, y = node % w, node // w
            for dx, dy in NEIGHBORS4:
                nx, ny = x + dx, y + dy
                if not grid.in_bounds(nx, ny):
                    continue
                neighbor = grid.index(nx, ny)
                if neighbor in traversable and neighbor not in distances:
                    distances[neighbor] = distances[node] + 1
                    queue.append(neighbor)

        frontiers = set()
        for node in distances:
            x, y = node % w, node // w
            for dx, dy in NEIGHBORS4:
                nx, ny = x + dx, y + dy
                if grid.in_bounds(nx, ny) and grid.data[grid.index(nx, ny)] == UNKNOWN:
                    frontiers.add(node)
                    break
        clusters = []
        while frontiers:
            root = frontiers.pop()
            component = [root]
            queue = deque([root])
            while queue:
                node = queue.popleft()
                x, y = node % w, node // w
                for dx, dy in NEIGHBORS8:
                    nx, ny = x + dx, y + dy
                    neighbor = grid.index(nx, ny) if grid.in_bounds(nx, ny) else -1
                    if neighbor in frontiers:
                        frontiers.remove(neighbor)
                        component.append(neighbor)
                        queue.append(neighbor)
            if len(component) >= self.min_frontier_cells:
                clusters.append(component)

        candidates = []
        for cluster in clusters:
            # Nearest reachable representative avoids choosing a goal in unknown.
            for node in sorted(cluster, key=lambda n: (distances[n], n)):
                cx, cy = node % w, node // w
                wx, wy = grid.world(cx, cy)
                if not self.inside_bounds(wx, wy):
                    continue
                if any(hypot(wx-bx, wy-by) < r for bx, by, r in self.blacklist):
                    continue
                unknown_neighbors = [
                    (cx+dx, cy+dy) for dx, dy in NEIGHBORS4
                    if grid.in_bounds(cx+dx, cy+dy)
                    and grid.data[grid.index(cx+dx, cy+dy)] == UNKNOWN
                ]
                if not unknown_neighbors:
                    continue
                ux = sum(v[0]-cx for v in unknown_neighbors)
                uy = sum(v[1]-cy for v in unknown_neighbors)
                yaw = atan2(uy, ux) + grid.origin_yaw
                distance = distances[node] * grid.resolution
                candidates.append(FrontierGoal(wx, wy, yaw,
                                                len(cluster), distance))
                break
        self.last_reason = '' if candidates else 'no_frontier'
        # Prioritize travel distance, then information-gain proxy (cluster size).
        return min(candidates, key=lambda g: (g.path_length_m, -g.size, g.x, g.y)) if candidates else None
