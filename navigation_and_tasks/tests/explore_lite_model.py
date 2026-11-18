"""Python model of explore_lite (m-explore-ros2, vendored in src/third_party) for offline tests.

A line-by-line port of the parts that decide where the robot goes:
  * Costmap2DClient::updateFullMap   occupancy -> cost translation table
  * FrontierSearch::searchFrom       BFS from the nearest free cell over non-increasing
                                     cost, frontier = unknown cell with a free 4-neighbour,
                                     grown over 8-neighbours, min size in metres
  * FrontierSearch::frontierCost     potential_scale*min_distance*res - gain_scale*size*res
  * Explore::makePlan / reachedGoal  lowest cost non-blacklisted frontier, centroid goal,
                                     blacklist on aborted goals (tolerance 5 cells),
                                     "no frontiers" -> EXPLORATION_COMPLETE and stop
  * LEO PATCH face_frontier          goal yaw from the robot towards the centroid
  * LEO PATCH centroid               the first frontier cell is counted in the centroid
                                     (upstream_centroid=True reproduces the upstream bias)

Not modelled: the progress timeout (the mock robot teleports) and timers. The C++ code is
what runs on the robot; this model only lets the mission be tested without ROS.
"""
from collections import deque
from math import atan2, hypot

FREE_SPACE, LETHAL, NO_INFORMATION = 0, 254, 255


def translate(value):
    if value == -1:
        return NO_INFORMATION
    if value == 0:
        return FREE_SPACE
    if value == 99:
        return 253
    if value == 100:
        return LETHAL
    return 1 + (251 * (value - 1)) // 97


class ExploreLiteModel:
    def __init__(self, potential_scale=3.0, gain_scale=1.0, min_frontier_size=0.3,
                 face_frontier=True, upstream_centroid=False):
        self.potential_scale = potential_scale
        self.gain_scale = gain_scale
        self.min_frontier_size = min_frontier_size
        self.face_frontier = face_frontier
        self.upstream_centroid = upstream_centroid
        self.blacklist = []
        self.running = False
        self.goals = 0

    # ----- FrontierSearch --------------------------------------------------------------

    def search(self, grid, data, rx, ry):
        w, h, res = grid.width, grid.height, grid.resolution
        cmap = [translate(v) for v in data]
        mx = int((rx - grid.origin_x) // res)
        my = int((ry - grid.origin_y) // res)
        if not (0 <= mx < w and 0 <= my < h):
            return []
        pos = my * w + mx

        def nhood4(i):
            out = []
            if i % w > 0:
                out.append(i - 1)
            if i % w < w - 1:
                out.append(i + 1)
            if i >= w:
                out.append(i - w)
            if i < w * (h - 1):
                out.append(i + w)
            return out

        def nhood8(i):
            out = nhood4(i)
            if i % w > 0 and i >= w:
                out.append(i - 1 - w)
            if i % w > 0 and i < w * (h - 1):
                out.append(i - 1 + w)
            if i % w < w - 1 and i >= w:
                out.append(i + 1 - w)
            if i % w < w - 1 and i < w * (h - 1):
                out.append(i + 1 + w)
            return out

        def nearest_free(start):
            seen = {start}
            q = deque([start])
            while q:
                i = q.popleft()
                if cmap[i] == FREE_SPACE:
                    return i
                for n in nhood8(i):
                    if n not in seen:
                        seen.add(n)
                        q.append(n)
            return None

        def world(i):
            return (grid.origin_x + (i % w + 0.5) * res, grid.origin_y + (i // w + 0.5) * res)

        frontier_flag = set()

        def is_new_frontier(i):
            if cmap[i] != NO_INFORMATION or i in frontier_flag:
                return False
            return any(cmap[n] == FREE_SPACE for n in nhood4(i))

        def build(initial):
            refx, refy = world(pos)
            size = 1
            if self.upstream_centroid:
                cx, cy, min_d = 0.0, 0.0, float('inf')
            else:
                cx, cy = world(initial)
                min_d = hypot(refx - cx, refy - cy)
            q = deque([initial])
            while q:
                i = q.popleft()
                for n in nhood8(i):
                    if is_new_frontier(n):
                        frontier_flag.add(n)
                        wx, wy = world(n)
                        size += 1
                        cx += wx
                        cy += wy
                        min_d = min(min_d, hypot(refx - wx, refy - wy))
                        q.append(n)
            return {'size': size, 'x': cx / size, 'y': cy / size, 'min_distance': min_d}

        start = nearest_free(pos)
        start = pos if start is None else start
        visited = {start}
        q = deque([start])
        frontiers = []
        while q:
            i = q.popleft()
            for n in nhood4(i):
                if cmap[n] <= cmap[i] and n not in visited:
                    visited.add(n)
                    q.append(n)
                elif is_new_frontier(n):
                    frontier_flag.add(n)
                    f = build(n)
                    if f['size'] * res >= self.min_frontier_size:
                        frontiers.append(f)
        for f in frontiers:
            f['cost'] = (self.potential_scale * f['min_distance'] * res
                         - self.gain_scale * f['size'] * res)
        frontiers.sort(key=lambda f: f['cost'])
        return frontiers

    # ----- Explore ---------------------------------------------------------------------

    def on_blacklist(self, x, y, res):
        return any(abs(x - bx) < 5 * res and abs(y - by) < 5 * res for bx, by in self.blacklist)

    def make_plan(self, grid, data, rx, ry):
        """('goal', x, y, yaw) or ('complete',) (explore_lite then stops itself)."""
        frontiers = self.search(grid, data, rx, ry)
        candidates = [f for f in frontiers
                      if not self.on_blacklist(f['x'], f['y'], grid.resolution)]
        if not candidates:
            self.running = False
            return ('complete',)
        f = candidates[0]
        yaw = atan2(f['y'] - ry, f['x'] - rx) if self.face_frontier else 0.0
        self.goals += 1
        return ('goal', f['x'], f['y'], yaw)

    def goal_finished(self, success, x, y):
        if not success:
            self.blacklist.append((x, y))   # aborted with a Nav2 error code
