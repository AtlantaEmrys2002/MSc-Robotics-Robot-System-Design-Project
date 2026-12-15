"""Parking pose next to a bin that is in the map (seen by the lidar), RQ1.3.1.

The robot front must stay off the bin wall cells, so the arm position decides whether the
bin centre can be within 250 mm of the arm base at all.
"""
import random
import unittest

from leo_task_scheduler.approach import ApproachConfig, plan_approach
from leo_task_scheduler.frontier_exploration import Grid


def map_with_bin(rng, size=0.25, res=0.05, noise=0.01):
    """Free 4 x 4 m map with one bin at (0, 0): wall cells occupied, inside unknown."""
    w = h = 80
    ox, oy = -2.0 + rng.uniform(0, res), -2.0 + rng.uniform(0, res)   # cell alignment
    data = [0] * (w * h)
    grid = Grid(w, h, res, ox, oy, tuple(data))
    half, n = size / 2, 60
    for i in range(n):
        t = -half + size * i / (n - 1)
        for x, y in ((t, -half), (t, half), (-half, t), (half, t)):
            cx, cy = grid.cell(x + rng.gauss(0, noise), y + rng.gauss(0, noise))
            data[grid.index(cx, cy)] = 100
    for cx in range(w):
        for cy in range(h):
            x, y = ox + (cx + 0.5) * res, oy + (cy + 0.5) * res
            if abs(x) < 0.1 and abs(y) < 0.1 and data[grid.index(cx, cy)] == 0:
                data[grid.index(cx, cy)] = -1
    return Grid(w, h, res, ox, oy, tuple(data))


class BinApproachTests(unittest.TestCase):
    def poses(self, arm_x):
        rng = random.Random(1)
        cfg = ApproachConfig(arm_x_m=arm_x)
        return [plan_approach(map_with_bin(rng), (0.0, 0.0), (1.0, 0.3), cfg)
                for _ in range(40)], cfg

    def test_arm_at_the_front_edge_always_has_a_pose_within_reach(self):
        poses, cfg = self.poses(0.20)       # the simulation's assumption (sim.yaml)
        self.assertTrue(all(p is not None for p in poses))
        self.assertLessEqual(max(p.arm_distance(cfg) for p in poses), 0.25 + 1e-9)

    def test_arm_150_mm_ahead_has_no_pose_for_a_mapped_bin(self):
        """Documents the limit: with perception_bridge.yaml's 0.15 m no bin is registered.
        If this starts failing, the geometry changed: update docs/simulation.md."""
        poses, _ = self.poses(0.15)
        self.assertTrue(all(p is None for p in poses))


if __name__ == '__main__':
    unittest.main()
