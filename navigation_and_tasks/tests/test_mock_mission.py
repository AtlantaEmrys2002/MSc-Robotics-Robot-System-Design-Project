"""Offline end-to-end mission: real scheduler + real explorer logic + mock world.

No ROS. The loop below plays the role of the ROS adapters (scheduler node, explorer node,
mock_world node) so the whole mission logic can be checked on any computer:
explore an unknown arena, find blocks of unknown colours, register bins, deliver,
return home (RQ4.1.1, RQ4.3, RQ4.3.1, RQ4.4, RQ4.4.1, RQ4.4.2).

Perception goes through the same code as the perception_bridge node: raw detections in
Millicent's format (HSV colour, shape type) -> HueClassifier (colour groups, colours not
known in advance) -> DetectionTracker (stable IDs, filtering) -> plan_approach (RQ1.2.1).
The mock arm only places a block if the bin really has its colour.
"""
import unittest

import random
from math import hypot, radians

from leo_task_scheduler.approach import ApproachConfig, plan_approach
from leo_task_scheduler.colour import HueClassifier
from leo_task_scheduler.core import Bin, Pose, Scheduler, Target
from leo_task_scheduler.coverage import CameraCoverage
from leo_task_scheduler.exploration import ExplorerLogic
from leo_task_scheduler.frontier_exploration import FrontierExplorer, Grid
from leo_task_scheduler.mock_world_model import RGB_COLOURS, World
from leo_task_scheduler.tracking import DetectionTracker

# Mock geometry: podium/bin cells reach ~0.2 m from the centre on the coarse 10 cm mock
# map, so the mock arm base is placed further forward to leave a margin. Real values are
# in perception_bridge.yaml (MEASURE).
MOCK_APPROACH = ApproachConfig(arm_x_m=0.30, keepout_radius_m=0.25)


def lidar_map(world):
    """What SLAM would publish: only the part seen so far, growing during the mission."""
    ox, oy, width, height, data = world.slam_map()
    return Grid(width, height, world.resolution, ox, oy, tuple(data))


def run_mission(world, max_steps=3000, camera_coverage=True, repeat_search=True,
                return_home=False, time_limit_steps=None):
    """Run until the mission ends. `time_limit_steps` plays the 20 min limit (C2)."""
    s = Scheduler(expected_targets=3, return_home=return_home)
    explorer = FrontierExplorer(robot_radius_m=0.25, min_frontier_cells=3,
                                bounds=None)   # arena size not known in advance
    coverage = CameraCoverage(range_m=2.0, fov_deg=80.0) if camera_coverage else None
    logic = ExplorerLogic(explorer, empty_maps_required=2, max_failures=8, coverage=coverage,
                          repeat_search=repeat_search)

    def moved():
        logic.observe(lidar_map(world), *world.robot)   # camera sees on every stop

    tracker = DetectionTracker(min_hits=2, report_period_s=3.0)
    classifier = HueClassifier()
    noise = random.Random(7)
    map_id = 0
    moved()
    log = []
    s.start()
    for step in range(max_steps):
        now = step * 0.5
        if time_limit_steps is not None and step >= time_limit_steps and s.time_up():
            log.append(('time limit', step))
        if s.state in ('COMPLETED', 'ERROR', 'STOPPED'):
            break
        for frame in range(3):                               # perception -> bridge
            for thing, x, y in world.visible():              # (a few camera frames)
                h, sat, val = thing.hsv
                kind = 'bin' if thing.shape == 'Bin' else 'block'
                h = (h + noise.uniform(-2, 2)) % 180
                label = classifier.classify(h, sat, val)
                tracker.add(kind, label, x, y, now + frame * 0.1,
                            tuple(world.robot[:2]), hsv=(h, sat, val))
        for track in tracker.due_reports(now):
            approach = plan_approach(lidar_map(world), (track.x, track.y),
                                     tuple(world.robot[:2]), MOCK_APPROACH)
            if approach is None:
                tracker.mark_reported(track, now, accepted=False)
                continue
            parking = Pose(approach.x, approach.y, approach.yaw)
            try:
                if track.kind == 'block':
                    s.submit(Target(track.ident, track.ident, Pose(track.x, track.y, 0),
                                    parking))
                    log.append(('found', track.ident, track.color))
                else:
                    s.register_bin(Bin(track.color, Pose(track.x, track.y, 0), parking))
                    log.append(('bin', track.color))
                tracker.mark_reported(track, now, accepted=True)
            except ValueError:
                tracker.mark_reported(track, now, accepted=False)  # duplicate / not now
        command = s.next_command()
        if command is not None:
            op = command.operation
            log.append((s.state, op))
            if op == 'explore':
                logic.resume()
                ok, holding = True, None
            elif op == 'pause_explore':
                logic.pause()
                ok, holding = True, None
            elif op == 'navigate':
                ok, holding = world.navigate(*command.pose.__dict__.values()), None
                map_id += 1
                moved()
            elif op == 'pick':
                ok, _ = world.pick()
                holding = world.holding()
            elif op == 'place':
                ok, message = world.place()
                if not ok:
                    log.append(('place failed', message))
                holding = world.holding()
            else:  # shutdown
                ok, holding = True, None
            s.finish(command.token, ok, holding)
            continue
        if logic.running:                                    # explorer node
            action = logic.step(lidar_map(world), map_id, world.robot[0], world.robot[1])
            if action is None:
                map_id += 1  # SLAM publishes a new map every few seconds
                continue
            if action[0] == 'goal':
                goal = action[1]
                reached = world.navigate(goal.x, goal.y, goal.yaw)
                map_id += 1
                moved()
                action = logic.goal_finished(reached)
            if action is not None and action[0] == 'restart':
                log.append(('new search pass', logic.passes))
            elif action is not None and action[0] == 'done':
                log.append(('search exhausted', action[1]))
                s.close_input()
        elif s.state == 'WAITING_FOR_BIN':
            break  # perception did not see the bin: would time out in the real node
    return s, logic, log


class MockMissionTests(unittest.TestCase):
    def test_full_mission_all_blocks_delivered(self):
        world = World(lidar_range=12.0)    # RPLIDAR A2M12 range
        s, logic, log = run_mission(world)
        self.assertEqual(s.state, 'COMPLETED', s.snapshot())
        self.assertEqual(s.outcome, 'all_delivered')
        self.assertEqual(len(s.completed), 3)
        self.assertEqual(len(s.seen), 3)   # delivered/carried blocks never re-reported
        self.assertFalse([e for e in log if e[0] == 'place failed'], log)  # right bins
        self.assertTrue(all(t.delivered for t in world.things if t.kind == 'block'))
        # Team decision: stops after the last block (at the bins next to the start).
        self.assertLess(abs(world.robot[0]) + abs(world.robot[1]), 1.5)
        self.assertNotIn(('RETURNING_HOME', 'navigate'), log)
        self.assertIn(('SHUTTING_DOWN', 'shutdown'), log)      # RQ4.4.2
        self.assertEqual(len(s.bins), 3)   # three colour groups, one bin each

    def test_unreachable_block_keeps_searching_until_time_limit(self):
        world = World()
        hidden = world.find('block', 'block_b')
        world.box(hidden.x - 0.7, hidden.x + 0.7, hidden.y - 0.7, hidden.y - 0.6)
        world.box(hidden.x - 0.7, hidden.x - 0.6, hidden.y - 0.7, hidden.y + 0.7)
        world.box(hidden.x - 0.7, hidden.x + 0.7, hidden.y + 0.6, hidden.y + 0.7)
        world.box(hidden.x + 0.6, hidden.x + 0.7, hidden.y - 0.7, hidden.y + 0.7)
        s, logic, log = run_mission(world, time_limit_steps=1500)
        self.assertEqual(s.state, 'COMPLETED', s.snapshot())
        self.assertEqual(s.outcome, 'time_limit')                   # C2: stops at 20 min
        self.assertEqual(len(s.completed), 2)
        self.assertTrue(world.find('block', 'block_a').delivered)
        self.assertTrue(world.find('block', 'block_c').delivered)
        self.assertGreaterEqual(logic.passes, 2)                    # searched again
        self.assertNotIn(('SHUTTING_DOWN', 'shutdown'), log)

    def test_return_home_variant_still_available(self):
        # DR RQ4.4.1 behaviour (return_home_when_done: true, repeat_search: false).
        world = World()
        hidden = world.find('block', 'block_b')
        world.box(hidden.x - 0.7, hidden.x + 0.7, hidden.y - 0.7, hidden.y - 0.6)
        world.box(hidden.x - 0.7, hidden.x - 0.6, hidden.y - 0.7, hidden.y + 0.7)
        world.box(hidden.x - 0.7, hidden.x + 0.7, hidden.y + 0.6, hidden.y + 0.7)
        world.box(hidden.x + 0.6, hidden.x + 0.7, hidden.y - 0.7, hidden.y + 0.7)
        s, logic, log = run_mission(world, repeat_search=False, return_home=True)
        self.assertEqual(s.outcome, 'search_exhausted')
        self.assertEqual(world.robot[:2], [0.0, 0.0])

    def test_lidar_only_exploration_misses_a_block(self):
        # Why camera coverage exists: the lidar maps the arena from far away, so
        # lidar frontiers run out while a block was never within camera range.
        world = World(lidar_range=12.0)
        s, logic, log = run_mission(world, camera_coverage=False, repeat_search=False,
                                    return_home=True)
        self.assertEqual(s.outcome, 'search_exhausted')
        self.assertLess(len(s.completed), 3)

    def test_world_model_rules(self):
        world = World()
        self.assertFalse(world.navigate(2.1, 0.0, 0.0))             # inside a wall
        # Fake Nav2 drives around the wall (x 2.0-2.3, y -1.5..3.0), never through it.
        path = world.find_path(3.0, 0.0)
        self.assertIsNotNone(path)
        self.assertEqual(path[-1], (3.0, 0.0))
        pts = [tuple(world.robot[:2])] + path
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            for k in range(51):
                px, py = ax + (bx - ax) * k / 50, ay + (by - ay) * k / 50
                self.assertFalse(world.occupied(px, py), (px, py))
        self.assertGreater(max(py for _, py in path), 3.0)          # went round the top
        # A block walled in on all sides has no path, even though its goal pose is free.
        hidden = world.find('block', 'block_b')
        world.box(hidden.x - 1.0, hidden.x + 1.0, hidden.y - 1.0, hidden.y - 0.9)
        world.box(hidden.x - 1.0, hidden.x - 0.9, hidden.y - 1.0, hidden.y + 1.0)
        world.box(hidden.x - 1.0, hidden.x + 1.0, hidden.y + 0.9, hidden.y + 1.0)
        world.box(hidden.x + 0.9, hidden.x + 1.0, hidden.y - 1.0, hidden.y + 1.0)
        self.assertTrue(world.reachable(hidden.x + 0.5, hidden.y))
        self.assertFalse(world.navigate(hidden.x + 0.5, hidden.y, 0.0))
        self.assertEqual(world.pick(), (False, 'block out of reach'))
        self.assertGreater(world.known_fraction(), 0.05)
        self.assertLess(world.known_fraction(), 0.8)                # arena not all visible
        self.assertNotIn('block_a', [t.ident for t, _, _ in world.visible()])  # hidden


class FakeArmFromArmBase(unittest.TestCase):
    """The fake arm measures reach from the arm base, not from the robot centre."""

    def test_place_uses_the_bin_the_arm_faces(self):
        # Seen in CI (irregular layout, red / green / blue): parked for the red bin at
        # (-0.38, 0.45) facing -126 deg, the robot centre was nearer the green bin
        # (0.47 m) than the red one (0.50 m), and the old fake arm (nearest bin to the
        # robot centre) dropped the red block into the green bin.
        world = World(layout='irregular', colours=RGB_COLOURS)
        red_bin = world.find('bin', color='red')
        green_bin = world.find('bin', color='green')
        block = world.find('block', color='red')
        block.held = True
        world.robot[:] = [-0.38, 0.45, radians(-126.0)]
        self.assertLess(hypot(green_bin.x + 0.38, green_bin.y - 0.45),
                        hypot(red_bin.x + 0.38, red_bin.y - 0.45))
        self.assertEqual(world.place(0.45, 0.30), (True, 'placed'))
        self.assertTrue(block.delivered)

if __name__ == '__main__':
    unittest.main()
