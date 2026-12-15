"""ROS-independent model of a fake test arena, used by mock_world (ROS) and offline tests.

Simulates what the real modules will provide, so that the scheduler and explorer can be
run end to end without a robot:
  * a ground-truth occupancy map of a netted arena with walls, podiums and bins
  * the part of the map the robot has "seen" (lidar ray casting, like SLAM would build)
  * perception: raw detections (like Millicent's module would publish) of blocks and
    bins within camera range, field of view (forward-looking camera) and line of sight,
    with colour names that are NOT known in advance. A delivered block is still seen
    inside its bin and the carried block is seen just in front of the robot, so the
    perception bridge's filtering is exercised too. Parking poses are NOT computed
    here: that is the bridge's job (approach.py).
  * Nav2: plans a path around walls on the true map (A* on a grid inflated by the robot
    radius); goals in obstacles or with no path fail
  * arm: pick succeeds only near the block, place only near the bin of the same colour

It does not simulate the controller, collisions, sensor noise or SLAM drift.
"""
import random
from dataclasses import dataclass, field
import heapq
from math import atan2, ceil, cos, hypot, pi, radians, sin

FREE, OCCUPIED, UNKNOWN = 0, 100, -1

# Rough names for OpenCV hues (0-180), only for logs.
HUE_NAMES = ((0, 'red'), (12, 'orange'), (27, 'yellow'), (50, 'green'), (85, 'cyan'),
             (110, 'blue'), (140, 'purple'), (165, 'pink'), (180, 'red'))


# The colours the team chose (agreed with the stakeholder): red, green and blue blocks and
# bins. (name, block_hsv, bin_hsv), OpenCV ranges. The red bin's hue (178) is on the other
# side of the hue circle from the red block's (2), as real red often is; the bins are matte.
RGB_COLOURS = [('red', (2.0, 220.0, 210.0), (178.0, 165.0, 165.0)),
               ('green', (60.0, 200.0, 190.0), (63.0, 150.0, 150.0)),
               ('blue', (117.0, 210.0, 200.0), (114.0, 160.0, 160.0))]


def hue_name(h):
    """Rough colour name of an OpenCV hue (0-180), only for logs."""
    return min(HUE_NAMES, key=lambda item: abs(item[0] - h % 180))[1]


def random_colours(rng, n=3, min_separation=20.0):
    """n block colours not known in advance: (name, block_hsv, bin_hsv).

    Hues are at least `min_separation` (OpenCV units, i.e. 40 degrees) apart, so that
    they are clearly different colours; sometimes one block is white or black instead.
    The bin has about the same hue but is matte (lower saturation and brightness).
    All HSV values are floats (the ROS HSV message rejects integers).
    """
    out = []
    if rng.random() < 0.25:
        tone = rng.choice(('white', 'black'))
        h = round(rng.uniform(0, 180), 1)
        if tone == 'white':
            out.append(('white_1', (h, 20.0, 235.0), (h, 30.0, 215.0)))
        else:
            out.append(('black_1', (h, 60.0, 30.0), (h, 50.0, 40.0)))
    hues = []
    while len(out) + len(hues) < n:
        h = rng.uniform(0, 180)
        if all(min(abs(h - g), 180 - abs(h - g)) >= min_separation for g in hues):
            hues.append(h)
    for k, h in enumerate(hues):
        s, v = rng.uniform(150, 240), rng.uniform(140, 240)
        bin_h = (h + rng.uniform(-3, 3)) % 180
        out.append(('%s_%d' % (hue_name(h), k + 2),
                    (round(h, 1), float(round(s)), float(round(v))),
                    (round(bin_h, 1), float(round(max(90.0, s * rng.uniform(0.65, 0.85)))),
                     float(round(v * rng.uniform(0.7, 0.9))))))
    rng.shuffle(out)
    return out


@dataclass
class Thing:
    """A block or bin in the fake arena, with its measured HSV colour and shape."""
    ident: str
    color: str
    x: float
    y: float
    kind: str               # 'block' or 'bin'
    hsv: tuple = (0.0, 0.0, 0.0)  # what the camera measures (OpenCV ranges)
    shape: str = 'Bin'      # perception 'type': Pyramid / Cuboid / Cube / Sphere / Bin
    held: bool = False
    delivered: bool = False


def inside(poly, x, y):
    """Point-in-polygon (ray casting)."""
    hit = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            hit = not hit
    return hit


BINS = (('bin_1', 'purple', -0.7, -0.8, (143.0, 120.0, 100.0)),
        ('bin_2', 'orange', -0.6, 0.0, (16.0, 170.0, 180.0)),
        ('bin_3', 'yellow', -0.7, 0.8, (27.0, 150.0, 190.0)))

# Arena shapes. The robot is never told any of this: it only sees what the lidar maps.
# Each layout: outline polygon (None = the x_min..y_max rectangle), interior walls
# (x0, x1, y0, y1) and blocks (ident, colour, x, y, hsv, shape). Bins are next to the
# start in every layout (C4).
LAYOUTS = {
    'square': (None,
               [(2.0, 2.3, -1.5, 3.0), (4.5, 4.8, 2.0, 6.5), (0.9, 1.3, 3.8, 4.2)],
               [('block_a', 'orange', 3.5, 0.3, (14.0, 210.0, 220.0), 'Cube'),
                ('block_b', 'purple', 6.0, 5.5, (140.0, 160.0, 130.0), 'Sphere'),
                ('block_c', 'yellow', 0.3, 5.6, (29.0, 200.0, 230.0), 'Pyramid')]),
    # L-shaped room: the top-right quarter is outside.
    'l_shape': ([(-1.2, -1.5), (7.0, -1.5), (7.0, 2.0), (3.0, 2.0), (3.0, 6.5),
                 (-1.2, 6.5)],
                [(1.2, 1.5, -1.5, 1.0), (0.5, 2.0, 3.5, 3.8)],
                [('block_a', 'orange', 5.8, 0.6, (14.0, 210.0, 220.0), 'Cube'),
                 ('block_b', 'purple', 2.2, 5.6, (140.0, 160.0, 130.0), 'Sphere'),
                 ('block_c', 'yellow', -0.3, 4.6, (29.0, 200.0, 230.0), 'Pyramid')]),
    # No right angles, a notch in one side and angled walls.
    'irregular': ([(-1.2, -1.8), (4.0, -2.2), (6.5, -0.5), (7.0, 3.5), (4.5, 4.0),
                   (5.5, 6.5), (1.0, 7.0), (-1.5, 4.0)],
                  [(2.0, 2.3, -1.0, 2.5), (3.0, 4.2, 5.0, 5.3)],
                  [('block_a', 'orange', 5.6, 1.5, (14.0, 210.0, 220.0), 'Cube'),
                   ('block_b', 'purple', 3.4, 6.1, (140.0, 160.0, 130.0), 'Sphere'),
                   ('block_c', 'yellow', -0.4, 4.4, (29.0, 200.0, 230.0), 'Pyramid')]),
}


@dataclass
class World:
    # Arena = inside of the walls, map frame (the start pose is the origin, facing +x).
    """Fake test arena (ROS-independent): ground-truth map, lidar-revealed map, fake perception, Nav2 and arm."""
    x_min: float = -1.0
    x_max: float = 7.0
    y_min: float = -1.5
    y_max: float = 6.5
    resolution: float = 0.1
    lidar_range: float = 4.0
    camera_range: float = 2.5
    camera_fov_deg: float = 80.0  # forward-looking camera, like the real one
    robot: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    things: list = field(default_factory=list)
    layout: str = 'square'        # see LAYOUTS
    # None: the fixed orange / purple / yellow set. An int: random colours from that seed
    # (checks that nothing depends on particular colours). colours=RGB_COLOURS: the red /
    # green / blue set the team chose.
    colour_seed: object = None
    colours: object = None   # explicit [(name, block_hsv, bin_hsv)] x 3 (tests)

    def __post_init__(self):
        if self.layout not in LAYOUTS:
            raise ValueError('layout must be one of ' + ', '.join(LAYOUTS))
        self.outline = LAYOUTS[self.layout][0]
        if self.outline is not None:     # grid around the polygon
            xs = [p[0] for p in self.outline]
            ys = [p[1] for p in self.outline]
            self.x_min, self.x_max, self.y_min, self.y_max = min(xs), max(xs), min(ys), max(ys)
        margin = 0.5
        self.origin_x = self.x_min - margin
        self.origin_y = self.y_min - margin
        self.width = int(round((self.x_max - self.x_min + 2 * margin) / self.resolution))
        self.height = int(round((self.y_max - self.y_min + 2 * margin) / self.resolution))
        self.truth = [FREE] * (self.width * self.height)
        self.known = [False] * (self.width * self.height)
        self._inflated = {}
        for i in range(self.width * self.height):
            x, y = self.center(i % self.width, i // self.width)
            if not self.in_arena(x, y):
                self.truth[i] = OCCUPIED        # arena walls and everything outside them
        if not self.things:
            self.default_layout()
        self.reveal()

    # ----- layout ----------------------------------------------------------------------

    def in_arena(self, x, y):
        """True if (x, y) lies inside the arena walls."""
        if self.outline is None:
            return self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max
        return inside(self.outline, x, y)

    def box(self, x0, x1, y0, y1):
        """Mark the rectangle [x0, x1] x [y0, y1] as occupied in the ground-truth map."""
        self._inflated = {}
        for i in range(self.width * self.height):
            x, y = self.center(i % self.width, i // self.width)
            if x0 <= x <= x1 and y0 <= y <= y1:
                self.truth[i] = OCCUPIED

    def default_layout(self):
        """Place the walls, blocks on podiums and bins of the selected layout."""
        _, walls, blocks = LAYOUTS[self.layout]
        # Walls / obstacles that hide parts of the arena from the start (A19, C3).
        for wall in walls:
            self.box(*wall)
        # Colours are measured as HSV; the robot never sees the names (they are only used
        # by the fake arm to check that a block went into the right bin).
        colours, bin_order = self.block_colours(blocks)
        # Blocks on podiums.
        for (ident, _, x, y, _, shape), (name, hsv, _) in zip(blocks, colours):
            self.things.append(Thing(ident, name, x, y, 'block', hsv, shape))
            self.box(x - 0.15, x + 0.15, y - 0.15, y + 0.15)
        # Bins close together next to the start point, not in a perfect line (C4).
        # Matte bins: same hue as their blocks, lower saturation/brightness.
        for (ident, _, x, y, _), k in zip(BINS, bin_order):
            name, _, hsv = colours[k]
            self.things.append(Thing(ident, name, x, y, 'bin', hsv, 'Bin'))
            self.box(x - 0.15, x + 0.15, y - 0.15, y + 0.15)

    def block_colours(self, blocks):
        """Colours [(name, block_hsv, bin_hsv)] for the three blocks, and the bin order.

        bin_order[i] is the index (into the colours) of the colour of bin BINS[i].
        """
        if self.colours is not None:
            return list(self.colours), [2, 0, 1]
        if self.colour_seed is None:   # the fixed set of the layout
            bin_hsv = {name: hsv for _, name, _, _, hsv in BINS}
            colours = [(name, hsv, bin_hsv[name]) for _, name, _, _, hsv, _ in blocks]
            names = [c[0] for c in colours]
            return colours, [names.index(name) for _, name, _, _, _ in BINS]
        rng = random.Random(self.colour_seed)
        return random_colours(rng), rng.sample(range(3), 3)

    def colour_summary(self):
        """One-line list of every block and bin with its colour name and HSV (for logs)."""
        return ', '.join('%s %s hsv(%.0f, %.0f, %.0f)' % (t.ident, t.color, *t.hsv)
                         for t in self.things)

    # ----- grid helpers ----------------------------------------------------------------

    def center(self, cx, cy):
        """World coordinates of the centre of cell (cx, cy)."""
        return (self.origin_x + (cx + 0.5) * self.resolution,
                self.origin_y + (cy + 0.5) * self.resolution)

    def cell(self, x, y):
        """Cell containing world point (x, y)."""
        return (int((x - self.origin_x) // self.resolution),
                int((y - self.origin_y) // self.resolution))

    def in_grid(self, cx, cy):
        """True if cell (cx, cy) lies inside the grid."""
        return 0 <= cx < self.width and 0 <= cy < self.height

    def occupied(self, x, y):
        """True if (x, y) is occupied or outside the grid."""
        cx, cy = self.cell(x, y)
        return not self.in_grid(cx, cy) or self.truth[cy * self.width + cx] == OCCUPIED

    def clearance(self, x, y, radius):
        """True if no occupied cell lies within `radius` of (x, y)."""
        steps = max(1, ceil(radius / self.resolution))
        for k in range(steps + 1):
            r = radius * k / steps
            for a in range(16):
                if self.occupied(x + r * cos(a * pi / 8), y + r * sin(a * pi / 8)):
                    return False
        return True

    def line_of_sight(self, x0, y0, x1, y1, ignore_radius=0.35):
        """True if no occupied cell lies between the points (ignoring the target itself)."""
        dist = hypot(x1 - x0, y1 - y0)
        steps = max(1, int(dist / (self.resolution / 2)))
        for k in range(1, steps):
            x = x0 + (x1 - x0) * k / steps
            y = y0 + (y1 - y0) * k / steps
            if hypot(x1 - x, y1 - y) < ignore_radius:
                break
            if self.occupied(x, y):
                return False
        return True

    # ----- lidar / map -----------------------------------------------------------------

    def reveal(self):
        """Mark cells the lidar can see from the current pose as known (ray casting)."""
        rx, ry = self.robot[0], self.robot[1]
        rays = 360
        for a in range(rays):
            angle = 2 * pi * a / rays
            r = 0.0
            while r <= self.lidar_range:
                x, y = rx + r * cos(angle), ry + r * sin(angle)
                cx, cy = self.cell(x, y)
                if not self.in_grid(cx, cy):
                    break
                i = cy * self.width + cx
                self.known[i] = True
                if self.truth[i] == OCCUPIED:
                    break
                r += self.resolution / 2

    def map_data(self):
        """Full-size map with cells not yet seen by the lidar set to unknown."""
        return [t if k else UNKNOWN for t, k in zip(self.truth, self.known)]

    def slam_map(self, margin_cells=10):
        """The map as SLAM publishes it: only the part seen so far (plus a margin of
        unknown cells), growing as the robot explores, like slam_toolbox's /map.

        Returns (origin_x, origin_y, width, height, data). Nothing about the arena
        outside what the lidar has seen (its size, shape or walls) is in it.
        """
        xs = [i % self.width for i, k in enumerate(self.known) if k]
        ys = [i // self.width for i, k in enumerate(self.known) if k]
        if not xs:
            xs, ys = [self.cell(*self.robot[:2])[0]], [self.cell(*self.robot[:2])[1]]
        x0, x1 = min(xs) - margin_cells, max(xs) + margin_cells
        y0, y1 = min(ys) - margin_cells, max(ys) + margin_cells
        data = []
        for cy in range(y0, y1 + 1):
            for cx in range(x0, x1 + 1):
                if self.in_grid(cx, cy) and self.known[cy * self.width + cx]:
                    data.append(self.truth[cy * self.width + cx])
                else:
                    data.append(UNKNOWN)
        return (self.origin_x + x0 * self.resolution, self.origin_y + y0 * self.resolution,
                x1 - x0 + 1, y1 - y0 + 1, data)

    def known_fraction(self):
        """Fraction of the arena already seen by the lidar."""
        cells = [i for i in range(self.width * self.height)
                 if self.in_arena(*self.center(i % self.width, i // self.width))]
        return sum(self.known[i] for i in cells) / len(cells)

    # ----- perception ------------------------------------------------------------------

    def visible(self):
        """Things the camera sees now, as (thing, x, y) in the map frame."""
        rx, ry, ryaw = self.robot
        seen = []
        for thing in self.things:
            if thing.held:  # carried block: seen just in front of the robot
                seen.append((thing, rx + 0.3 * cos(ryaw), ry + 0.3 * sin(ryaw)))
                continue
            if hypot(thing.x - rx, thing.y - ry) > self.camera_range:
                continue
            bearing = atan2(thing.y - ry, thing.x - rx) - self.robot[2]
            bearing = (bearing + pi) % (2 * pi) - pi
            if abs(bearing) > radians(self.camera_fov_deg) / 2:
                continue
            if not self.line_of_sight(rx, ry, thing.x, thing.y):
                continue
            seen.append((thing, thing.x, thing.y))
        return seen

    # ----- Nav2 and arm ----------------------------------------------------------------

    def reachable(self, x, y, robot_radius=0.2):
        """Fake Nav2's only check: the goal pose is inside the arena and clear of obstacles."""
        return self.in_arena(x, y) and self.clearance(x, y, robot_radius)

    def set_pose(self, x, y, yaw, reveal=True):
        """Move the fake robot; optionally reveal the map from the new pose."""
        self.robot[:] = [x, y, yaw]
        if reveal:
            self.reveal()

    def inflated(self, radius):
        """Cells whose centre is closer than `radius` to an obstacle (cached per radius)."""
        if radius not in self._inflated:
            r = int(ceil(radius / self.resolution))
            offsets = [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1)
                       if hypot(dx, dy) * self.resolution <= radius]
            blocked = [False] * (self.width * self.height)
            for i, t in enumerate(self.truth):
                if t != OCCUPIED:
                    continue
                cx, cy = i % self.width, i // self.width
                for dx, dy in offsets:
                    if self.in_grid(cx + dx, cy + dy):
                        blocked[(cy + dy) * self.width + cx + dx] = True
            self._inflated[radius] = blocked
        return self._inflated[radius]

    def find_path(self, x, y, robot_radius=0.2):
        """Fake global planner: A* from the robot to (x, y) around walls on the true map.

        Returns waypoints [(x, y), ...] ending exactly at the goal, or None if there is no
        path. Cells near the start and the goal are allowed even inside the inflation
        (the goal itself was already checked by `reachable`, like Nav2's tolerance).
        """
        blocked = self.inflated(robot_radius)
        sx, sy = self.robot[0], self.robot[1]
        start, goal = self.cell(sx, sy), self.cell(x, y)
        if not (self.in_grid(*start) and self.in_grid(*goal)):
            return None
        near = robot_radius + self.resolution

        def free(c):
            px, py = self.center(*c)
            if hypot(px - sx, py - sy) <= near or hypot(px - x, py - y) <= near:
                return not self.occupied(px, py)
            return not blocked[c[1] * self.width + c[0]]

        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        came = {start: None}
        cost = {start: 0.0}
        todo = [(0.0, start)]
        while todo:
            _, c = heapq.heappop(todo)
            if c == goal:
                break
            for dx, dy, d in steps:
                n = (c[0] + dx, c[1] + dy)
                if not self.in_grid(*n) or not free(n):
                    continue
                g = cost[c] + d
                if g < cost.get(n, float('inf')):
                    cost[n], came[n] = g, c
                    heapq.heappush(todo, (g + hypot(goal[0] - n[0], goal[1] - n[1]), n))
        if goal not in came:
            return None
        cells = []
        c = goal
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        points = [(sx, sy)] + [self.center(*c) for c in cells[1:-1]] + [(x, y)]
        # Shortcut: keep only the corners needed to stay on free cells.
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not self._segment_free(points[i], points[j], free):
                j -= 1
            out.append(points[j])
            i = j
        return out[1:]

    def _segment_free(self, a, b, free):
        n = max(1, int(hypot(b[0] - a[0], b[1] - a[1]) / (self.resolution / 2)))
        for k in range(n + 1):
            c = self.cell(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if not self.in_grid(*c) or not free(c):
                return False
        return True

    def navigate(self, x, y, yaw, robot_radius=0.2):
        """Fake Nav2: succeed and teleport if the goal is free and a path around walls exists."""
        if not self.reachable(x, y, robot_radius) or \
                self.find_path(x, y, robot_radius) is None:
            return False
        self.set_pose(x, y, yaw)
        return True

    def find(self, kind, ident=None, color=None):
        """First thing of the given kind (and ID / colour, if given), or None."""
        for thing in self.things:
            if thing.kind == kind and (ident is None or thing.ident == ident) and \
                    (color is None or thing.color == color.strip().lower()):
                return thing
        return None

    def arm_point(self, arm_x=0.0):
        """Map position of the arm base: arm_x metres ahead of the robot centre."""
        rx, ry, ryaw = self.robot
        return rx + arm_x * cos(ryaw), ry + arm_x * sin(ryaw)

    def pick(self, reach=0.6, arm_x=0.0):
        """Fake arm: picks the nearest undelivered block within `reach` metres of the arm.

        Like the real arm, it re-detects the block close up, so the block ID and colour
        label used by the scheduler (assigned by the perception bridge) do not matter.
        Distances are measured from the arm base, `arm_x` metres ahead of the robot centre
        (0 = robot centre).
        """
        if any(t.held for t in self.things):
            return False, 'already holding a block'
        rx, ry = self.arm_point(arm_x)
        candidates = [t for t in self.things if t.kind == 'block' and not t.delivered]
        if not candidates:
            return False, 'no block left'
        block = min(candidates, key=lambda t: hypot(t.x - rx, t.y - ry))
        if hypot(block.x - rx, block.y - ry) > reach:
            return False, 'block out of reach'
        block.held = True
        return True, 'picked'

    def place(self, reach=0.6, arm_x=0.0):
        """Fake arm: drops the held block into the bin nearest to the arm, within reach.

        Succeeds only if that bin really has the block's colour, so a wrong colour match
        by the perception bridge makes the mission fail here. Distances are measured from
        the arm base, as in pick(): with two bins close together the parking pose can be
        about as far from both by the robot centre, but the arm faces the right one.
        """
        held = [t for t in self.things if t.held]
        if not held:
            return False, 'not holding a block'
        block = held[0]
        rx, ry = self.arm_point(arm_x)
        bins = [t for t in self.things if t.kind == 'bin']
        bin_ = min(bins, key=lambda t: hypot(t.x - rx, t.y - ry))
        if hypot(bin_.x - rx, bin_.y - ry) > reach:
            return False, 'no bin in reach'
        if bin_.color != block.color:
            return False, 'WRONG BIN: %s block at %s bin' % (block.color, bin_.color)
        block.held, block.delivered = False, True
        block.x, block.y = bin_.x + 0.02, bin_.y - 0.03  # now lies inside the bin
        return True, 'placed'

    def holding(self):
        """True if the fake arm holds a block."""
        return any(t.held for t in self.things)
