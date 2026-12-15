"""explore_lite (m-explore-ros2) + camera-coverage gate, without ROS.

The robot runs the real C++ explore_lite (src/third_party). Here it is replaced by a
line-by-line Python model (explore_lite_model.py) so the mission can be checked offline:
real scheduler + real coverage gate + real perception bridge logic + mock world.
"""
import random
import unittest

from explore_lite_model import ExploreLiteModel
from leo_task_scheduler.coverage import CameraCoverage
from leo_task_scheduler.coverage_gate import COMPLETE, IN_PROGRESS, STARTED, CoverageGate
from leo_task_scheduler.colour import HueClassifier
from leo_task_scheduler.colour_keys import ColourKeys
from leo_task_scheduler.core import Bin, Pose, Scheduler, Target
from leo_task_scheduler.frontier_exploration import Grid
from leo_task_scheduler.mock_world_model import RGB_COLOURS, World, random_colours
from leo_task_scheduler.approach import plan_approach
from leo_task_scheduler.tracking import DetectionTracker
from test_mock_mission import MOCK_APPROACH, lidar_map


def run_mission(world, coverage=True, repeat_search=False, return_home=False,
                time_limit_steps=None, max_steps=4000, on_exhausted='return_home',
                named=False):
    """named=True: like the robot now runs: start-up bin survey and colour-name keys
    (colour_keys.py, the perception bridge's logic); False: similarity keys only."""
    s = Scheduler(expected_targets=3, return_home=return_home,
                  on_exhausted=on_exhausted, survey_bins=named)
    keys = ColourKeys() if named else None
    cov = CameraCoverage(range_m=2.0, fov_deg=80.0) if coverage else None
    gate = CoverageGate(cov, bounds=None,   # arena size not known in advance
                        repeat_search=repeat_search, min_pass_sec=15.0)
    lite = ExploreLiteModel(min_frontier_size=0.3)
    tracker = DetectionTracker(min_hits=2, report_period_s=3.0)
    classifier = HueClassifier()
    noise = random.Random(7)
    log = []

    def moved():
        gate.observe(lidar_map(world), *world.robot)

    def apply(actions):
        for action in actions:
            if action[0] == 'forward':
                lite.running = action[1]
            elif action[0] == 'resume_later':
                lite.running = True
            elif action[0] == 'new_pass':
                log.append(('new search pass', gate.passes))
                moved()
            elif action[0] == 'search_done':
                log.append(('search exhausted',))
                s.close_input()

    moved()
    s.start()
    for step in range(max_steps):
        now = step * 0.5
        if time_limit_steps is not None and step >= time_limit_steps and s.time_up():
            log.append(('time limit', step))
        if s.state in ('COMPLETED', 'ERROR', 'STOPPED'):
            break
        for frame in range(3):
            for thing, x, y in world.visible():
                h, sat, val = thing.hsv
                kind = 'bin' if thing.shape == 'Bin' else 'block'
                h = (h + noise.uniform(-2, 2)) % 180
                label = classifier.classify(h, sat, val)
                tracker.add(kind, label, x, y, now + frame * 0.1, tuple(world.robot[:2]),
                            hsv=(h, sat, val))
        for name, track in (keys.bins_to_register(tracker) if keys else ()):
            approach = plan_approach(lidar_map(world), (track.x, track.y),
                                     tuple(world.robot[:2]), MOCK_APPROACH)
            if approach is not None:
                s.register_bin(Bin(name, Pose(track.x, track.y, 0),
                                   Pose(approach.x, approach.y, approach.yaw)))
                keys.accepted(name, track)
                log.append(('bin registered', name, s.state))
        for track in tracker.due_reports(now):
            if keys:
                key = keys.key_for(tracker, track)
                if key is None:
                    continue
            else:
                key = track.ident if track.kind == 'block' else track.color
            approach = plan_approach(lidar_map(world), (track.x, track.y),
                                     tuple(world.robot[:2]), MOCK_APPROACH)
            if approach is None:
                tracker.mark_reported(track, now, accepted=False)
                continue
            parking = Pose(approach.x, approach.y, approach.yaw)
            try:
                if track.kind == 'block':
                    s.submit(Target(track.ident, key, Pose(track.x, track.y, 0), parking))
                else:
                    s.register_bin(Bin(key, Pose(track.x, track.y, 0), parking))
                tracker.mark_reported(track, now, accepted=True)
            except ValueError:
                tracker.mark_reported(track, now, accepted=False)
        command = s.next_command()
        if command is not None:
            op = command.operation
            log.append((s.state, op))
            ok, holding = True, None
            if op == 'explore':
                was_released = gate.released
                apply(gate.request(True, now))
                if not was_released and gate.released:
                    lite.running = True     # explore_lite starts on its first map
            elif op == 'pause_explore':
                apply(gate.request(False, now))
            elif op == 'navigate':
                ok = world.navigate(*command.pose.__dict__.values())
                moved()
            elif op == 'pick':
                ok, _ = world.pick()
                holding = world.holding()
            elif op == 'place':
                ok, _ = world.place()
                holding = world.holding()
            s.finish(command.token, ok, holding)
            continue
        if lite.running:
            grid = lidar_map(world)
            plan = lite.make_plan(grid, gate.search_map(grid), world.robot[0], world.robot[1])
            if plan[0] == 'complete':
                apply(gate.status(COMPLETE, now))
                continue
            _, gx, gy, yaw = plan
            reached = world.navigate(gx, gy, yaw)
            moved()
            lite.goal_finished(reached, gx, gy)
        elif s.state == 'WAITING_FOR_BIN':
            break
    return s, gate, lite, log


def wall_in(world, ident):
    t = world.find('block', ident)
    world.box(t.x - 0.7, t.x + 0.7, t.y - 0.7, t.y - 0.6)
    world.box(t.x - 0.7, t.x - 0.6, t.y - 0.7, t.y + 0.7)
    world.box(t.x - 0.7, t.x + 0.7, t.y + 0.6, t.y + 0.7)
    world.box(t.x + 0.6, t.x + 0.7, t.y - 0.7, t.y + 0.7)


class ExploreLiteMissionTests(unittest.TestCase):
    def test_explore_lite_with_camera_coverage_delivers_all_blocks(self):
        world = World()
        s, gate, lite, log = run_mission(world)
        self.assertEqual(s.state, 'COMPLETED', s.snapshot())
        self.assertEqual(s.outcome, 'all_delivered')
        self.assertTrue(all(t.delivered for t in world.things if t.kind == 'block'))
        self.assertGreater(lite.goals, 0)

    def test_map_starts_small_and_grows(self):
        # No map is loaded: at the start the robot only has what the lidar sees from there.
        world = World(layout='irregular', lidar_range=4.0)
        start = lidar_map(world)
        full = world.width * world.height
        self.assertLess(start.width * start.height, full)
        s, gate, lite, log = run_mission(world)
        end = lidar_map(world)
        self.assertGreater(end.width * end.height, start.width * start.height)
        self.assertEqual(s.outcome, 'all_delivered')

    def test_l_shaped_and_irregular_arenas(self):
        # The real arena need not be a rectangle; the robot is never told its shape.
        for layout in ('l_shape', 'irregular'):
            with self.subTest(layout=layout):
                world = World(layout=layout)
                self.assertEqual(world.visible(), [])            # nothing visible at start
                s, gate, lite, log = run_mission(world)
                self.assertEqual((s.state, s.outcome), ('COMPLETED', 'all_delivered'),
                                 s.snapshot())

    def test_unknown_random_colours_delivered_to_matching_bins(self):
        # Block colours are not known in advance: random hues (and sometimes a white or
        # black block), matte bins with slightly different HSV, bins in random order.
        for seed in range(6):
            with self.subTest(seed=seed):
                world = World(colour_seed=seed)
                s, gate, lite, log = run_mission(world)
                self.assertEqual(s.outcome, 'all_delivered',
                                 (world.colour_summary(), s.snapshot()))
                self.assertTrue(all(t.delivered for t in world.things if t.kind == 'block'))

    def test_random_colours_in_other_arena_shapes(self):
        for layout, seed in (('l_shape', 11), ('irregular', 12)):
            with self.subTest(layout=layout):
                world = World(layout=layout, colour_seed=seed)
                s, gate, lite, log = run_mission(world)
                self.assertEqual(s.outcome, 'all_delivered',
                                 (world.colour_summary(), s.snapshot()))

    def test_random_colours_are_floats_for_the_ros_message(self):
        # leo_task_interfaces/HSV has float fields; an int aborts mock_world (PR #12 CI).
        for seed in range(50):
            for _, block, bin_ in random_colours(random.Random(seed)):
                self.assertTrue(all(isinstance(v, float) for v in block + bin_), (seed, block, bin_))

    def test_red_across_the_hue_wrap_is_one_colour(self):
        # Red is near 0 and near 180 in OpenCV hue: a block at 178 and its bin at 2.
        colours = [('red', (178.0, 220.0, 200.0), (2.0, 160.0, 160.0)),
                   ('green', (60.0, 200.0, 180.0), (58.0, 150.0, 140.0)),
                   ('blue', (115.0, 210.0, 190.0), (117.0, 150.0, 150.0))]
        world = World(colours=colours)
        s, gate, lite, log = run_mission(world)
        self.assertEqual(s.outcome, 'all_delivered', s.snapshot())

    def test_team_rgb_colours(self):
        # The colours the team chose (mock_world default block_colours: rgb).
        s, gate, lite, log = run_mission(World(colours=RGB_COLOURS))
        self.assertEqual(s.outcome, 'all_delivered', s.snapshot())

    def test_bins_surveyed_first_and_paired_by_colour_name(self):
        # As the robot now runs: look round at the start, register the red / green / blue
        # bins by name, then search; every block found goes straight to its bin.
        for layout in ('square', 'l_shape', 'irregular'):
            world = World(layout=layout, colours=RGB_COLOURS)
            s, gate, lite, log = run_mission(world, named=True)
            self.assertEqual(sorted(s.bins), ['blue', 'green', 'red'], layout)
            first_explore = next(i for i, e in enumerate(log) if e[1:] == ('explore',))
            registered = [e for e in log[:first_explore] if e[0] == 'bin registered']
            self.assertEqual(len(registered), 3, (layout, log[:first_explore]))
            self.assertTrue(all(e[2] == 'SURVEYING_BINS' for e in registered), registered)
            states = {e[0] for e in log}
            self.assertNotIn('WAITING_FOR_BIN', states, layout)
            self.assertNotIn('NAVIGATING_TO_BIN_AREA', states, layout)
            self.assertNotEqual(s.state, 'ERROR', (layout, s.error))   # no wrong bin
            self.assertEqual(len([t for t in world.things if t.delivered]), len(s.completed))
        self.assertEqual(s.outcome, 'all_delivered', s.snapshot())    # irregular

    def test_known_gap_frontier_behind_a_wall_end(self):
        # Known exploration gap (not caused by the bin survey): explore_lite blacklists a
        # frontier whose centroid is unreachable (here at the end of a wall) and never
        # clears its blacklist, so the room behind it is not searched and the run ends
        # with search_exhausted. Whether it happens depends on the path taken. If this
        # test starts failing because all blocks are delivered, the gap has been fixed:
        # turn it into an all_delivered check.
        s, gate, lite, log = run_mission(World(colours=RGB_COLOURS), named=True)
        self.assertIn(s.outcome, ('search_exhausted', 'all_delivered'))
        if s.outcome == 'search_exhausted':
            self.assertTrue(lite.blacklist)

    def test_colour_names_fall_back_to_similarity(self):
        # Random colours (mostly not red / green / blue; two may both look "red") and a red
        # block whose bin is seen as orange: these are paired by colour similarity.
        for layout in ('square', 'l_shape', 'irregular'):
            for seed in range(10):
                s, gate, lite, log = run_mission(World(layout=layout, colour_seed=seed),
                                                 named=True)
                self.assertEqual(s.outcome, 'all_delivered', (layout, seed, s.snapshot()))
        colours = [('red', (2.0, 220.0, 210.0), (24.0, 200.0, 200.0)),
                   RGB_COLOURS[1], RGB_COLOURS[2]]
        s, gate, lite, log = run_mission(World(layout='irregular', colours=colours), named=True)
        self.assertEqual(s.outcome, 'all_delivered', s.snapshot())
        self.assertIn('red', s.bins)   # similarity-matched bin registered under 'red'

    def test_explore_lite_on_the_lidar_map_alone_misses_blocks(self):
        # Why the gate exists: with the plain SLAM map explore_lite stops once the lidar
        # has mapped the arena (12 m range), before the camera has seen every block.
        world = World(lidar_range=12.0)
        s, gate, lite, log = run_mission(world, coverage=False, repeat_search=False,
                                         return_home=True)
        self.assertEqual(s.outcome, 'search_exhausted')
        self.assertLess(len(s.completed), 3)

    def test_unreachable_block_search_exhausted_returns_to_start(self):
        # RQ4.4.1 (default): nothing left to explore, fewer than three blocks.
        world = World()
        wall_in(world, 'block_b')
        s, gate, lite, log = run_mission(world)
        self.assertEqual((s.state, s.outcome), ('COMPLETED', 'search_exhausted'), s.snapshot())
        self.assertEqual(len(s.completed), 2)
        self.assertIn(('search exhausted',), log)
        self.assertEqual(world.robot[:2], [0.0, 0.0])               # back at the start

    def test_unreachable_block_keeps_searching_until_time_limit(self):
        # Optional behaviour: repeat_search + when_search_exhausted: keep_searching.
        world = World()
        wall_in(world, 'block_b')
        s, gate, lite, log = run_mission(world, time_limit_steps=1500, repeat_search=True,
                                         on_exhausted='keep_searching')
        self.assertEqual(s.outcome, 'time_limit', s.snapshot())
        self.assertEqual(len(s.completed), 2)
        self.assertGreaterEqual(gate.passes, 2)                 # searched again
        self.assertIn(('new search pass', 2), log)


class CentroidPatchTests(unittest.TestCase):
    def test_upstream_centroid_is_pulled_towards_the_origin(self):
        # Free 10 x 10 cell room with an open column of unknown cells on its right.
        w, h, res = 20, 10, 0.1
        data = []
        for y in range(h):
            for x in range(w):
                data.append(0 if x < 10 else (-1 if x == 10 else 100))
        grid = Grid(w, h, res, 5.0, 5.0, tuple(data))   # map far from the origin
        true_x = 5.0 + 10.5 * res
        fixed = ExploreLiteModel(min_frontier_size=0.1).search(grid, data, 5.5, 5.5)[0]
        buggy = ExploreLiteModel(min_frontier_size=0.1, upstream_centroid=True) \
            .search(grid, data, 5.5, 5.5)[0]
        self.assertAlmostEqual(fixed['x'], true_x)
        self.assertAlmostEqual(fixed['y'], 5.0 + 5 * res)        # middle of the column
        self.assertLess(buggy['x'], true_x - 0.5)                 # off by more than 0.5 m


class CoverageGateTests(unittest.TestCase):
    def test_map_withheld_until_first_request_then_only_changes_forwarded(self):
        gate = CoverageGate()
        self.assertFalse(gate.released)
        self.assertEqual(gate.request(False, 0.0), [])
        self.assertEqual(gate.request(True, 1.0), [])             # map released
        self.assertTrue(gate.released)
        self.assertEqual(gate.request(True, 2.0), [])             # no repeat
        self.assertEqual(gate.request(False, 3.0), [('forward', False)])
        self.assertEqual(gate.request(False, 4.0), [])            # never repeat a pause
        self.assertEqual(gate.request(True, 5.0), [('forward', True)])

    def test_started_while_paused_is_paused(self):
        gate = CoverageGate()
        gate.request(True, 0.0)
        gate.request(False, 1.0)
        self.assertEqual(gate.status(STARTED, 2.0), [('forward', False)])
        self.assertEqual(gate.status(IN_PROGRESS, 2.5), [('forward', False)])

    def test_complete_starts_a_new_pass_and_clears_coverage(self):
        cov = CameraCoverage()
        gate = CoverageGate(cov, repeat_search=True, min_pass_sec=10.0)
        gate.request(True, 0.0)
        cov.covered.add((1, 1))
        self.assertEqual(gate.status(COMPLETE, 100.0), [('new_pass',), ('resume_later',)])
        self.assertEqual(gate.passes, 2)
        self.assertEqual(cov.covered, set())

    def test_quick_completion_is_retried_without_clearing(self):
        cov = CameraCoverage()
        gate = CoverageGate(cov, repeat_search=True, min_pass_sec=10.0,
                            max_quick_completions=3)
        gate.request(True, 0.0)
        cov.covered.add((1, 1))
        self.assertEqual(gate.status(COMPLETE, 1.0), [('resume_later',)])
        self.assertEqual(gate.status(COMPLETE, 2.0), [('resume_later',)])
        self.assertEqual(gate.status(COMPLETE, 3.0)[0], ('new_pass',))   # third time
        self.assertEqual(gate.passes, 2)

    def test_complete_while_paused_or_without_repeat(self):
        gate = CoverageGate(repeat_search=False)
        gate.request(True, 0.0)
        gate.request(False, 1.0)
        self.assertEqual(gate.status(COMPLETE, 50.0), [])
        gate.request(True, 60.0)
        self.assertEqual(gate.status(COMPLETE, 100.0), [('search_done',)])
        self.assertTrue(gate.done)
        self.assertEqual(gate.request(True, 110.0), [])           # stays done

    def test_bounds_and_unseen_floor_in_search_map(self):
        grid = Grid(4, 1, 1.0, 0.0, 0.0, (0, 0, 0, 100))
        cov = CameraCoverage(range_m=1.0, fov_deg=360.0, robot_radius_m=0.0)
        gate = CoverageGate(cov, bounds=[0.0, 2.9, -1.0, 1.0])
        gate.observe(grid, 0.5, 0.5, 0.0)
        # cell 0 seen (free), cell 1 seen, cell 2 unseen -> unknown, cell 3 outside bounds
        self.assertEqual(gate.search_map(grid), (0, 0, -1, 100))


if __name__ == '__main__':
    unittest.main()
