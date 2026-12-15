"""Detection tracking and approach planning (no ROS)."""
import unittest
from math import hypot, pi

from leo_task_scheduler.approach import ApproachConfig, footprint_free, plan_approach
from leo_task_scheduler.frontier_exploration import Grid
from leo_task_scheduler.tracking import DetectionTracker


def room(size_m=4.0, res=0.05, origin=-2.0, blocks=()):
    n = int(round(size_m / res))
    data = []
    for cy in range(n):
        for cx in range(n):
            x, y = origin + (cx + 0.5) * res, origin + (cy + 0.5) * res
            occupied = any(x0 <= x <= x1 and y0 <= y <= y1 for x0, x1, y0, y1 in blocks)
            data.append(100 if occupied else 0)
    return Grid(n, n, res, origin, origin, tuple(data))


CFG = ApproachConfig(arm_x_m=0.20, keepout_radius_m=0.10)


class ApproachTests(unittest.TestCase):
    def test_open_space_parks_facing_target_within_reach(self):
        a = plan_approach(room(), (0.0, 0.0), (1.5, 0.0), CFG)
        self.assertIsNotNone(a)
        self.assertAlmostEqual(a.standoff, CFG.min_standoff, places=6)
        self.assertLessEqual(a.arm_distance(CFG), 0.25 + 1e-9)            # RQ1.2.1
        self.assertGreater(a.x, 0)                                        # robot side
        self.assertAlmostEqual(abs(a.yaw), pi, places=6)                  # facing -x

    def test_parking_pose_avoids_an_object_that_is_not_in_the_map(self):
        """Another bin lower than the lidar plane, on the robot's side of the target."""
        other = (0.45, 0.0, 0.15)
        a = plan_approach(room(), (0.0, 0.0), (1.5, 0.0), CFG, avoid=[other])
        self.assertIsNotNone(a)
        self.assertGreater(hypot(a.x - other[0], a.y - other[1]), 0.15 + 0.2)
        self.assertLessEqual(a.arm_distance(CFG), 0.25 + 1e-9)

    def test_blocked_side_uses_another_direction(self):
        grid = room(blocks=[(0.15, 2.0, -2.0, 2.0)])   # wall right of the block
        a = plan_approach(grid, (0.0, 0.0), (1.5, 0.0), CFG)
        self.assertIsNotNone(a)
        self.assertLess(a.x, 0.15)
        self.assertTrue(footprint_free(grid, a.x, a.y, a.yaw, CFG, (0.0, 0.0)))

    def test_unreachable_geometry_returns_none(self):
        # Arm mounted at the centre: robot front + podium already exceed 250 mm.
        cfg = ApproachConfig(arm_x_m=0.0, keepout_radius_m=0.15)
        self.assertGreater(cfg.min_standoff, cfg.max_standoff)
        self.assertIsNone(plan_approach(room(), (0.0, 0.0), (1.0, 0.0), cfg))

    def test_enclosed_target_returns_none(self):
        grid = room(blocks=[(-0.6, 0.6, 0.5, 0.6), (-0.6, 0.6, -0.6, -0.5),
                            (0.5, 0.6, -0.6, 0.6), (-0.6, -0.5, -0.6, 0.6)])
        self.assertIsNone(plan_approach(grid, (0.0, 0.0), (1.5, 0.0), CFG))

    def test_unknown_cells_are_not_free(self):
        grid = room()
        data = list(grid.data)
        for i in range(len(data)):
            if (i % grid.width) * grid.resolution + grid.origin_x > 0.1:
                data[i] = -1
        grid = Grid(grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y,
                    tuple(data))
        a = plan_approach(grid, (0.0, 0.0), (1.5, 0.0), CFG)
        self.assertLess(a.x, 0.0)  # cannot park on the unmapped side

    def test_footprint_is_rotated(self):
        # A ~0.4 m wide corridor along y fits a 0.42 x 0.30 robot only facing along y.
        grid = room(blocks=[(-2.0, -0.18, -2.0, 2.0), (0.18, 2.0, -2.0, 2.0)])
        narrow = ApproachConfig(length_m=0.42, width_m=0.30, padding_m=0.0)
        self.assertTrue(footprint_free(grid, 0.0, 0.0, pi / 2, narrow))
        self.assertFalse(footprint_free(grid, 0.0, 0.0, 0.0, narrow))


class TrackerTests(unittest.TestCase):
    def setUp(self):
        self.t = DetectionTracker(min_hits=3, report_period_s=3.0)

    def feed(self, kind, color, x, y, n=3, start=0.0, robot=None):
        track = None
        for k in range(n):
            track = self.t.add(kind, color, x + 0.01 * k, y, start + k * 0.1, robot)
        return track

    def test_repeated_detections_become_one_stable_block(self):
        track = self.feed('block', 'Orange ', 2.0, 1.0)
        self.assertEqual(track.ident, 'orange_1')
        self.assertEqual(len(self.t.blocks), 1)
        self.assertEqual(self.t.due_reports(1.0), [track])

    def test_needs_min_hits(self):
        self.feed('block', 'red', 2.0, 1.0, n=2)
        self.assertEqual(self.t.due_reports(1.0), [])

    def test_two_blocks_same_colour_get_different_ids(self):
        a = self.feed('block', 'red', 2.0, 1.0)
        b = self.feed('block', 'red', 4.0, 1.0)
        self.assertNotEqual(a.ident, b.ident)

    def test_block_inside_known_bin_is_ignored(self):
        self.feed('bin', 'red', -0.6, 0.0)
        self.assertIsNone(self.t.add('block', 'red', -0.55, 0.05, 1.0))

    def test_block_already_tracked_then_bin_seen_stops_reports(self):
        track = self.feed('block', 'red', -0.55, 0.0)
        self.feed('bin', 'red', -0.6, 0.0, start=1.0)
        self.assertNotIn(track, self.t.due_reports(5.0))

    def test_block_on_robot_is_ignored(self):
        self.assertIsNone(self.t.add('block', 'red', 1.1, 1.0, 0.0, robot_xy=(1.0, 1.0)))

    def test_block_re_reported_only_while_seen(self):
        track = self.feed('block', 'red', 2.0, 1.0)
        self.t.mark_reported(track, 1.0, accepted=True)
        self.assertEqual(self.t.due_reports(2.0), [])        # too soon
        self.assertEqual(self.t.due_reports(10.0), [])       # not seen since
        self.t.add('block', 'red', 2.0, 1.0, 11.0)
        self.assertEqual(self.t.due_reports(11.0), [track])

    def test_bin_reported_until_accepted_and_when_moved(self):
        # A bin is sent under the colour of a block that goes into it.
        block = self.feed('block', 'blue', 3.0, 0.0)
        self.t.mark_reported(block, 0.5, accepted=True)
        self.feed('bin', 'blue', -0.6, 0.8)
        (entry,) = self.t.due_reports(1.0)
        self.assertEqual((entry.kind, entry.color, entry.alias_of), ('bin', 'blue_1', 'bin_1'))
        self.t.mark_reported(entry, 1.0, accepted=True)
        self.assertEqual(self.t.due_reports(10.0), [])
        for k in range(30):                       # better estimate, 0.15 m further
            self.t.add('bin', 'blue', -0.6, 0.95, 11.0 + k)
        self.assertEqual(self.t.due_reports(50.0), [entry])

    def test_invalid_input_ignored(self):
        self.assertIsNone(self.t.add('person', 'red', 0, 0, 0))
        self.assertIsNone(self.t.add('block', ' ', 0, 0, 0))


if __name__ == '__main__':
    unittest.main()
