"""Offline tests of the pass / fail rules used by the real-robot test scripts
(src/leo_nav_tests/leo_nav_tests/checks.py, docs/test-procedure.md)."""
import os
import sys
import unittest
from math import pi, radians

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'leo_nav_tests'))

from leo_nav_tests import checks  # noqa: E402
from leo_nav_tests.checks import FAIL, PASS, WARN  # noqa: E402


class GoalRules(unittest.TestCase):
    """T4: goals relative to the start pose and their tolerances."""

    def test_relative_goal_turns_with_the_start_heading(self):
        x, y, yaw = checks.relative_goal((1.0, 2.0, pi / 2), 1.0, 0.5, 0.0)
        self.assertAlmostEqual(x, 0.5)       # 0.5 m left of a robot facing +y is -x
        self.assertAlmostEqual(y, 3.0)
        self.assertAlmostEqual(yaw, pi / 2)

    def test_parse_goals(self):
        goals = checks.parse_goals('0.5,0,0; 1,0.5,90;')
        self.assertEqual(len(goals), 2)
        self.assertAlmostEqual(goals[1][2], radians(90))
        with self.assertRaises(ValueError):
            checks.parse_goals('1,2')
        with self.assertRaises(ValueError):
            checks.parse_goals(' ; ')

    def test_heading_error_wraps(self):
        _, dyaw = checks.pose_error((0, 0, radians(179)), (0, 0, radians(-179)))
        self.assertAlmostEqual(dyaw, radians(2))

    def test_judge_goal(self):
        goal = (1.0, 0.0, 0.0)
        self.assertEqual(checks.judge_goal(True, goal, (1.03, 0.0, 0.1))[0], PASS)
        self.assertEqual(checks.judge_goal(True, goal, (1.06, 0.0, 0.0))[0], FAIL)
        self.assertEqual(checks.judge_goal(True, goal, (1.0, 0.0, 0.2))[0], FAIL)
        self.assertEqual(checks.judge_goal(False, goal, (1.0, 0.0, 0.0))[0], FAIL)
        self.assertEqual(checks.judge_goal(True, goal, None)[0], FAIL)

    def test_k_of_n(self):
        self.assertEqual(checks.summarise_counts([PASS, FAIL, PASS], 2, 3), (PASS, 2))
        self.assertEqual(checks.summarise_counts([PASS, FAIL, FAIL], 2, 3), (FAIL, 1))
        self.assertEqual(checks.summarise_counts([PASS, PASS], 2, 3)[0], FAIL)  # too few runs


class PreflightRules(unittest.TestCase):
    """T1: rates, SLAM count, clock offset, ROS environment."""

    def test_rates(self):
        self.assertEqual(checks.judge_rate(10.0, 5.0, '/scan')[0], PASS)
        self.assertEqual(checks.judge_rate(2.0, 5.0, '/scan')[0], FAIL)
        self.assertEqual(checks.judge_rate(0.0, 5.0, '/scan')[0], FAIL)
        self.assertEqual(checks.judge_rate(None, 1.0, '/x', missing=WARN)[0], WARN)

    def test_slam_nodes(self):
        self.assertEqual(checks.judge_slam_nodes(0)[0], WARN)
        self.assertEqual(checks.judge_slam_nodes(1)[0], PASS)
        self.assertEqual(checks.judge_slam_nodes(2)[0], FAIL)

    def test_clock(self):
        self.assertEqual(checks.judge_clock_offset(0.05)[0], PASS)
        self.assertEqual(checks.judge_clock_offset(-0.5)[0], FAIL)
        self.assertEqual(checks.judge_clock_offset(None)[0], WARN)

    def test_env(self):
        self.assertEqual(checks.overall(checks.judge_ros_env({})), PASS)
        self.assertEqual(checks.overall(checks.judge_ros_env({'ROS_LOCALHOST_ONLY': '1'})), FAIL)
        self.assertEqual(checks.overall(checks.judge_ros_env(
            {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'localhost'})), FAIL)
        self.assertEqual(checks.overall([(PASS, ''), (WARN, '')]), WARN)


class RecoveryRules(unittest.TestCase):
    """T7: last progress (5 cm) and the time to the first recovery."""

    def test_stall_tracker(self):
        tracker = checks.StallTracker(radius=0.05)
        tracker.update(0.0, 0.0, 0.0)
        tracker.update(1.0, 0.3, 0.0)                 # moving
        self.assertEqual(tracker.update(2.0, 0.32, 0.0), 1.0)   # 2 cm: no progress
        self.assertEqual(tracker.update(3.0, 0.40, 0.0), 3.0)   # 10 cm: progress

    def test_judge(self):
        self.assertEqual(checks.judge_recovery(10.0, 41.0)[0], PASS)
        self.assertEqual(checks.judge_recovery(10.0, 50.0)[0], FAIL)
        self.assertEqual(checks.judge_recovery(10.0, None)[0], FAIL)
        self.assertEqual(checks.judge_recovery(None, None)[0], FAIL)


class ExplorationRules(unittest.TestCase):
    """T8 / T9: time from the request to 'search done'."""

    def test_run(self):
        rec = checks.ExplorationRecorder()
        rec.status(0.0, {'requested': False})
        self.assertEqual(rec.judge(5.0, 1200)[0], FAIL)            # never requested
        rec.status(10.0, {'requested': True, 'covered_fraction': 0.1, 'search_pass': 1,
                          'explore_lite': 'exploration_started'})
        rec.pose(0.0, 0.0)
        rec.pose(3.0, 4.0)                                         # jump: ignored
        rec.pose(3.5, 4.0)
        self.assertEqual(rec.judge(100.0, 1200)[0], FAIL)          # not done yet
        rec.status(310.0, {'requested': True, 'covered_fraction': 0.8, 'search_done': True,
                           'explore_lite': 'exploration_complete'})
        self.assertEqual(rec.judge(400.0, 1200)[0], PASS)
        self.assertAlmostEqual(rec.duration(400.0), 300.0)
        self.assertAlmostEqual(rec.max_coverage, 0.8)
        self.assertAlmostEqual(rec.path_length, 0.5)
        self.assertEqual(rec.lite_states, ['exploration_started', 'exploration_complete'])
        self.assertEqual(rec.judge(400.0, 200)[0], FAIL)           # too slow


def mission(states, final, goals_after=0):
    """A MissionRecorder fed with the given state sequence and final status."""
    rec = checks.MissionRecorder()
    for i, state in enumerate(states):
        rec.status(float(i), dict(final, state=state) if i == len(states) - 1 else
                   {'state': state})
    for _ in range(goals_after):
        rec.nav_goal_started(len(states) + 5.0)
    return rec


DELIVER = ['NAVIGATING_TO_OBJECT', 'PICKING', 'NAVIGATING_TO_BIN', 'CHECKING_BIN', 'PLACING']
BINS = {'red': [0.1, 0.2], 'green': [0.1, 0.5], 'blue': [0.1, 0.8]}


class MissionRules(unittest.TestCase):
    """T12 / T13: outcome, sequences, bins, time, no goals after the end."""

    def test_full_mission_passes(self):
        states = ['IDLE', 'SURVEYING_BINS', 'SEARCHING'] + DELIVER + ['SEARCHING'] + DELIVER + \
            ['SEARCHING'] + DELIVER + ['SHUTTING_DOWN', 'COMPLETED']
        rec = mission(states, {'outcome': 'all_delivered', 'completed': ['a', 'b', 'c'],
                               'expected_targets': 3, 'bins': BINS, 'elapsed_sec': 900.0})
        self.assertEqual(rec.deliveries(), 3)
        results = rec.judge()
        self.assertEqual(checks.overall(results), PASS, results)

    def test_failures_are_reported(self):
        states = ['IDLE', 'SEARCHING'] + DELIVER + ['ERROR']
        rec = mission(states, {'outcome': None, 'completed': ['a'], 'expected_targets': 3,
                               'bins': BINS, 'elapsed_sec': 1300.0, 'error': 'WRONG BIN'},
                      goals_after=2)
        results = rec.judge()
        self.assertEqual(checks.overall(results), FAIL)
        self.assertIn((FAIL, 'blocks delivered: 1 of 3'), results)
        self.assertIn((FAIL, 'mission time 1300 s (limit 1200 s)'), results)
        self.assertIn((FAIL, 'Nav2 goals after the end: 2'), results)
        self.assertTrue(any('WRONG BIN' in n for _, n in results))

    def test_blocks_missing(self):
        states = ['IDLE', 'SEARCHING'] + DELIVER + ['SEARCHING'] + DELIVER + \
            ['SEARCHING', 'RETURNING_HOME', 'COMPLETED']
        rec = mission(states, {'outcome': 'search_exhausted', 'completed': ['a', 'b'],
                               'expected_targets': 3, 'bins': BINS, 'elapsed_sec': 1000.0})
        self.assertEqual(checks.overall(rec.judge('search_exhausted')), PASS)
        self.assertEqual(checks.overall(rec.judge('all_delivered')), FAIL)

    def test_short_states_may_be_missing(self):
        # Seen on ROS 2: PICKING / PLACING / SHUTTING_DOWN fall between two status messages.
        states = ['IDLE', 'SEARCHING', 'NAVIGATING_TO_OBJECT', 'NAVIGATING_TO_BIN',
                  'SEARCHING', 'NAVIGATING_TO_OBJECT', 'PICKING', 'NAVIGATING_TO_BIN',
                  'PLACING', 'SEARCHING', 'NAVIGATING_TO_OBJECT', 'NAVIGATING_TO_BIN',
                  'COMPLETED']
        rec = mission(states, {'outcome': 'all_delivered', 'completed': ['a', 'b', 'c'],
                               'expected_targets': 3, 'bins': BINS, 'elapsed_sec': 200.0})
        rec.shutdown_requested = True
        self.assertEqual(rec.deliveries(), 3)
        self.assertEqual(checks.overall(rec.judge()), PASS)

    def test_no_shutdown_is_only_a_warning(self):
        states = ['IDLE'] + DELIVER * 3 + ['COMPLETED']
        rec = mission(states, {'outcome': 'all_delivered', 'completed': ['a', 'b', 'c'],
                               'expected_targets': 3, 'bins': BINS, 'elapsed_sec': 600.0})
        self.assertEqual(checks.overall(rec.judge()), WARN)

    def test_goal_just_at_the_end_is_not_counted(self):
        rec = mission(['IDLE', 'COMPLETED'], {'outcome': 'all_delivered'})
        rec.nav_goal_started(1.5)            # within 1 s of the end (status latency)
        self.assertEqual(rec.goals_after_end, 0)


if __name__ == '__main__':
    unittest.main()
