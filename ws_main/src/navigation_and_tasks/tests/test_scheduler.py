import unittest

from leo_task_scheduler.core import Bin, Pose, Scheduler, Target

HOME = Pose(0.0, 0.0, 0.0)


def bin_for(color, y):
    return Bin(color, Pose(-0.5, y, 0), Pose(-0.2, y, 3.14))


class Base(unittest.TestCase):
    def make(self, **kwargs):
        # Most tests below cover the DR RQ4.4 variant (return_home=True); the default team
        # behaviour (stop after the last block, time limit) is in DefaultBehaviourTests.
        options = dict(expected_targets=2, max_nav_retries=1, explore=False, return_home=True)
        options.update(kwargs)
        return Scheduler(['red', 'blue', 'green'], **options)

    def setUp(self):
        self.s = self.make()
        self.bins = {'red': bin_for('red', 0.0), 'blue': bin_for('blue', 2.0)}
        for item in self.bins.values():
            self.s.register_bin(item)
        self.target = Target('a', 'blue', Pose(3, 0, 0), Pose(2, 0, 0))

    def run_ok(self, operation, holding=None):
        command = self.s.next_command()
        self.assertIsNotNone(command, 'expected ' + operation)
        self.assertEqual(command.operation, operation)
        self.s.finish(command.token, True, holding)
        return command

    def deliver(self, target):
        """Drive one already-submitted target through to placement."""
        self.assertEqual(self.run_ok('navigate').pose, target.approach_pose)
        self.run_ok('pick', True)
        self.assertEqual(self.run_ok('navigate').pose, self.s.bins[target.color].approach_pose)
        self.run_ok('place', False)

    def begin(self):
        self.s.submit(self.target)
        self.s.start()

    def advance_to_pick(self):
        self.begin()
        self.s.finish(self.s.next_command().token, True)
        return self.s.next_command()


class MissionFlowTests(Base):
    def test_all_blocks_delivered_then_return_home_and_shut_down(self):
        # RQ4.3, RQ4.4, RQ4.4.2
        self.begin()
        second = Target('b', 'red', Pose(5, 0, 0), Pose(4, 0, 0))
        self.s.submit(second)
        self.deliver(self.target)
        self.assertEqual(self.s.completed, ['a'])
        self.deliver(second)
        self.assertEqual(self.s.state, 'RETURNING_HOME')
        self.assertEqual(self.run_ok('navigate').pose, HOME)
        self.assertEqual(self.s.state, 'SHUTTING_DOWN')
        self.run_ok('shutdown')
        self.assertEqual(self.s.state, 'COMPLETED')
        self.assertEqual(self.s.outcome, 'all_delivered')
        self.assertIs(self.s.holding, False)
        self.assertIsNone(self.s.next_command())

    def test_search_exhausted_returns_home_without_shutdown(self):
        # RQ4.4.1: not all blocks found -> back to start, but no shutdown.
        self.begin()
        self.deliver(self.target)
        self.assertIsNone(self.s.next_command())
        self.assertEqual(self.s.state, 'SEARCHING')
        self.s.close_input()
        self.assertEqual(self.run_ok('navigate').pose, HOME)
        self.assertEqual(self.s.state, 'COMPLETED')
        self.assertEqual(self.s.outcome, 'search_exhausted')
        self.assertEqual(self.s.completed, ['a'])

    def test_empty_queue_is_searching_not_complete(self):
        self.s.start()
        self.assertIsNone(self.s.next_command())
        self.assertEqual(self.s.state, 'SEARCHING')

    def test_return_home_failure_is_error(self):
        self.s.start()
        self.s.close_input()
        for _ in range(2):
            self.s.finish(self.s.next_command().token, False)
        self.assertEqual(self.s.state, 'ERROR')


class ExplorationTests(Base):
    def setUp(self):
        super().setUp()
        self.s.explore_enabled = True

    def test_explores_while_searching_and_pauses_before_driving(self):
        self.s.start()
        self.run_ok('explore')
        self.assertTrue(self.s.exploring)
        self.assertIsNone(self.s.next_command())  # explorer runs in the background
        self.s.submit(self.target)
        self.run_ok('pause_explore')
        self.assertFalse(self.s.exploring)
        self.assertEqual(self.run_ok('navigate').pose, self.target.approach_pose)

    def test_exploration_resumes_after_each_delivery(self):
        self.s.start()
        self.run_ok('explore')
        self.s.submit(self.target)
        self.run_ok('pause_explore')
        self.s.finish(self.s.next_command().token, True)
        self.run_ok('pick', True)
        self.run_ok('navigate')
        self.run_ok('place', False)
        self.run_ok('explore')

    def test_explorer_finishing_stops_exploration_and_goes_home(self):
        self.s.start()
        self.run_ok('explore')
        self.s.close_input()
        self.assertFalse(self.s.exploring)
        self.assertEqual(self.run_ok('navigate').pose, HOME)

    def test_never_navigates_while_exploring(self):
        self.s.start()
        self.run_ok('explore')
        self.s.submit(self.target)
        command = self.s.next_command()
        self.assertEqual(command.operation, 'pause_explore')
        self.s.finish(command.token, False, message='topic missing')
        self.assertEqual(self.s.state, 'ERROR')

    def test_disabled_exploration_never_requests_it(self):
        self.s.explore_enabled = False
        self.s.start()
        self.assertIsNone(self.s.next_command())


class BinRegistrationTests(Base):
    def setUp(self):
        self.s = self.make()
        self.target = Target('a', 'blue', Pose(3, 0, 0), Pose(2, 0, 0))

    def test_unknown_bin_goes_to_start_area_and_waits(self):
        # RQ4.3.1: bins are not known before the mission.
        self.begin()
        self.run_ok('navigate')
        self.run_ok('pick', True)
        self.assertEqual(self.s.state, 'NAVIGATING_TO_BIN_AREA')
        self.assertEqual(self.run_ok('navigate').pose, HOME)
        self.assertEqual(self.s.state, 'WAITING_FOR_BIN')
        # Look around in 45 degree steps: the bins may be behind the camera.
        yaws = [round(self.run_ok('navigate').pose.yaw, 3) for _ in range(7)]
        self.assertEqual(yaws, [0.785, 1.571, 2.356, 3.142, 3.927, 4.712, 5.498])
        self.assertIsNone(self.s.next_command())
        self.assertEqual(self.s.state, 'WAITING_FOR_BIN')
        blue = bin_for('blue', 1.0)
        self.s.register_bin(blue)
        self.assertEqual(self.run_ok('navigate').pose, blue.approach_pose)
        self.assertEqual(self.run_ok('place', False).pose, blue.approach_pose)
        self.assertEqual(self.s.completed, ['a'])

    def test_known_bin_skips_start_area(self):
        self.s.register_bin(bin_for('blue', 1.0))
        self.begin()
        self.run_ok('navigate')
        self.run_ok('pick', True)
        self.assertEqual(self.s.state, 'NAVIGATING_TO_BIN')

    def test_bin_seen_during_look_around(self):
        self.begin()
        self.run_ok('navigate')
        self.run_ok('pick', True)
        self.run_ok('navigate')
        self.run_ok('navigate')            # first quarter turn
        blue = bin_for('blue', 1.0)
        self.s.register_bin(blue)
        self.assertEqual(self.run_ok('navigate').pose, blue.approach_pose)

    def test_bin_wait_timeout_halts_with_payload(self):
        self.begin()
        self.run_ok('navigate')
        self.run_ok('pick', True)
        self.run_ok('navigate')
        self.s.bin_wait_timed_out()
        self.assertEqual(self.s.state, 'ERROR')
        self.assertIs(self.s.holding, True)

    def test_bin_can_be_refreshed_but_not_while_in_use(self):
        self.s.register_bin(bin_for('blue', 1.0))
        newer = bin_for('blue', 1.1)
        self.s.register_bin(newer)
        self.assertEqual(self.s.bins['blue'], newer)
        self.begin()
        self.run_ok('navigate')
        self.run_ok('pick', True)
        command = self.s.next_command()  # navigating to the blue bin
        # On the way: accepted, but the goal is kept; used on arrival (next tests).
        self.s.register_bin(bin_for('blue', 1.5))
        self.assertEqual(self.s.bins['blue'], newer)
        self.s.register_bin(bin_for('red', 0.0))  # other colours are fine
        self.s.finish(command.token, True)
        self.s.max_bin_reapproaches = 0
        self.assertEqual(self.s.next_command().operation, 'place')
        with self.assertRaises(ValueError):       # not while the arm is placing
            self.s.register_bin(bin_for('blue', 1.6))

    def to_the_bin(self):
        """Known blue bin at 1.0, block picked, navigation to the bin issued."""
        self.s.register_bin(bin_for('blue', 1.0))
        self.begin()
        self.run_ok('navigate')
        self.run_ok('pick', True)
        return self.s.next_command()

    def test_newest_bin_position_is_used_for_the_drop(self):
        """Seen slightly elsewhere on the way (camera only: the lidar may not see the
        bin): no second parking move, but the drop uses the new position."""
        command = self.to_the_bin()
        newer = bin_for('blue', 1.03)
        self.s.register_bin(newer)
        self.s.finish(command.token, True)
        self.assertEqual(self.s.state, 'CHECKING_BIN')
        self.assertEqual(self.s.next_command().operation, 'place')
        self.assertEqual(self.s.bins['blue'], newer)

    def test_parks_again_once_if_the_bin_is_somewhere_else(self):
        command = self.to_the_bin()
        newer = bin_for('blue', 1.2)
        self.s.register_bin(newer)
        self.s.finish(command.token, True)
        again = self.s.next_command()
        self.assertEqual((again.operation, again.pose), ('navigate', newer.approach_pose))
        self.s.register_bin(bin_for('blue', 1.4))     # moves again: no third approach
        self.s.finish(again.token, True)
        self.assertEqual(self.s.next_command().operation, 'place')
        self.assertEqual(self.s.bins['blue'], bin_for('blue', 1.4))

    def test_unchanged_bin_goes_straight_to_placing(self):
        command = self.to_the_bin()
        self.s.finish(command.token, True)
        self.assertEqual(self.s.next_command().operation, 'place')

    def test_unknown_colour_bin_rejected(self):
        with self.assertRaises(ValueError):
            self.s.register_bin(bin_for('purple', 0.0))



class UnknownColourTests(unittest.TestCase):
    """Colours are not known before the mission (team decision)."""

    def setUp(self):
        self.s = Scheduler(expected_targets=1, explore=False)

    def test_any_colour_accepted_and_matched_case_insensitively(self):
        self.s.register_bin(Bin(' Orange', Pose(-0.5, 0, 0), Pose(-0.2, 0, 3.14)))
        self.s.submit(Target('x', 'ORANGE', Pose(2, 0, 0), Pose(1.6, 0, 0)))
        self.assertEqual(self.s.bins['orange'].color, 'orange')
        self.assertEqual(self.s.snapshot()['bins'], {'orange': [-0.5, 0.0]})
        self.s.start()
        for operation, holding in (('navigate', None), ('pick', True), ('navigate', None),
                                   ('place', False)):
            command = self.s.next_command()
            self.assertEqual(command.operation, operation)
            self.s.finish(command.token, True, holding)
        self.assertEqual(self.s.completed, ['x'])
        self.assertEqual(self.s.state, 'SHUTTING_DOWN')   # stops; no return to start

    def test_block_waits_for_bin_of_its_own_colour(self):
        self.s.register_bin(Bin('purple', Pose(-0.5, 0, 0), Pose(-0.2, 0, 3.14)))
        self.s.submit(Target('x', 'yellow', Pose(2, 0, 0), Pose(1.6, 0, 0)))
        self.s.start()
        for operation, holding in (('navigate', None), ('pick', True), ('navigate', None)):
            command = self.s.next_command()
            self.s.finish(command.token, True, holding)
        self.assertEqual(self.s.state, 'WAITING_FOR_BIN')

    def test_empty_colour_rejected(self):
        with self.assertRaises(ValueError):
            self.s.submit(Target('x', '  ', Pose(2, 0, 0), Pose(1.6, 0, 0)))

    def test_optional_restriction_list(self):
        s = Scheduler(['Red', 'blue'])
        s.submit(Target('x', 'red', Pose(2, 0, 0), Pose(1.6, 0, 0)))
        with self.assertRaises(ValueError):
            s.submit(Target('y', 'green', Pose(2, 0, 0), Pose(1.6, 0, 0)))


class StaleTargetTests(Base):
    def test_dropped_target_can_be_reported_again(self):
        self.begin()
        self.s.next_command()  # navigate towards 'a' requested, not yet sent
        self.assertEqual(self.s.drop_active_target('stale'), 'a')
        self.assertEqual(self.s.state, 'SEARCHING')
        self.assertEqual(self.s.dropped, ['a'])
        self.assertIsNone(self.s.pending)
        self.s.submit(self.target)
        self.assertEqual(self.run_ok('navigate').pose, self.target.approach_pose)

    def test_cannot_drop_after_pick(self):
        self.advance_to_pick()
        with self.assertRaises(ValueError):
            self.s.drop_active_target('stale')


class DefaultBehaviourTests(Base):
    """Team decision 2026-11-06: stop after the last block; keep going until time is up."""

    def setUp(self):
        super().setUp()
        self.s.return_home = False

    def test_last_block_stops_without_returning(self):
        self.begin()
        second = Target('b', 'red', Pose(5, 0, 0), Pose(4, 0, 0))
        self.s.submit(second)
        self.deliver(self.target)
        self.deliver(second)
        self.assertEqual(self.s.state, 'SHUTTING_DOWN')
        self.run_ok('shutdown')
        self.assertEqual((self.s.state, self.s.outcome), ('COMPLETED', 'all_delivered'))

    def test_search_exhausted_can_stop_where_it_is(self):
        self.s.on_exhausted = 'stop'
        self.s.explore_enabled = True
        self.s.start()
        self.run_ok('explore')
        self.s.close_input()
        self.assertIsNone(self.s.next_command())
        self.assertEqual((self.s.state, self.s.outcome), ('COMPLETED', 'search_exhausted'))

    def test_search_exhausted_returns_to_start(self):
        # RQ4.4.1 (default): stop searching and return to the starting point.
        self.s.explore_enabled = True
        self.s.start()
        self.run_ok('explore')
        self.s.close_input()
        self.assertTrue(self.s.closed)
        home = self.s.next_command()
        self.assertEqual((home.operation, self.s.state), ('navigate', 'RETURNING_HOME'))
        self.s.finish(home.token, True)
        self.assertEqual((self.s.state, self.s.outcome), ('COMPLETED', 'search_exhausted'))

    def test_search_exhausted_keeps_searching_when_configured(self):
        self.s.on_exhausted = 'keep_searching'
        self.s.explore_enabled = True
        self.s.start()
        self.run_ok('explore')
        self.s.close_input()
        self.assertFalse(self.s.closed)
        self.assertEqual(self.run_ok('explore').operation, 'explore')   # search again
        self.s.submit(self.target)                                      # still accepted

    def test_time_up_stops_everything(self):
        pick = self.advance_to_pick()
        self.assertTrue(self.s.time_up())
        self.assertEqual((self.s.state, self.s.outcome), ('COMPLETED', 'time_limit'))
        self.assertIsNone(self.s.holding)          # pick was interrupted: payload unknown
        self.assertFalse(self.s.finish(pick.token, True, True))
        self.assertIsNone(self.s.next_command())
        self.assertFalse(self.s.time_up())         # only once

    def test_time_up_after_completion_is_ignored(self):
        self.s.state = 'COMPLETED'
        self.assertFalse(self.s.time_up())


class SafetyTests(Base):
    def test_duplicate_and_unknown_color_rejected(self):
        self.s.submit(self.target)
        with self.assertRaises(ValueError):
            self.s.submit(self.target)
        with self.assertRaises(ValueError):
            self.s.submit(Target('z', 'purple', Pose(1, 0, 0), Pose(0, 0, 0)))

    def test_bounded_navigation_retry_does_not_start_arm(self):
        self.begin()
        first = self.s.next_command()
        self.s.finish(first.token, False)
        retry = self.s.next_command()
        self.assertEqual(retry.operation, 'navigate')
        self.assertNotEqual(first.token, retry.token)
        self.assertFalse(self.s.finish(first.token, True))
        self.s.finish(retry.token, False)
        self.assertEqual(self.s.state, 'ERROR')
        self.assertIsNone(self.s.next_command())

    def test_pick_failure_halts_without_assuming_empty_payload(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, False)
        self.assertEqual(self.s.state, 'ERROR')
        self.assertIsNone(self.s.holding)
        self.assertIsNone(self.s.next_command())

    def test_failed_grasp_is_retried_then_block_given_up(self):
        # RQ2.4.1: up to 3 further attempts, then move on (keep searching).
        pick = self.advance_to_pick()
        for attempt in range(self.s.max_pick_retries):
            self.s.finish(pick.token, False, False)          # empty gripper confirmed
            self.assertEqual(self.s.state, 'PICKING')
            pick = self.s.next_command()
            self.assertEqual(pick.operation, 'pick')
        self.s.finish(pick.token, False, False)
        self.assertEqual(self.s.state, 'SEARCHING')
        self.assertEqual(self.s.given_up, ['a'])
        with self.assertRaises(ValueError):
            self.s.submit(self.target)                       # not attempted again

    def test_retry_succeeds_on_second_attempt(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, False, False)
        pick = self.s.next_command()
        self.s.finish(pick.token, True, True)
        self.assertEqual(self.s.state, 'NAVIGATING_TO_BIN')

    def test_failed_grasp_with_unknown_payload_is_an_error(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, False, None)
        self.assertEqual(self.s.state, 'ERROR')

    def test_block_dropped_before_the_bin_is_searched_for_again(self):
        # RQ2.4: the arm reports the block lost (place failed, gripper empty).
        pick = self.advance_to_pick()
        self.s.finish(pick.token, True, True)
        self.s.finish(self.s.next_command().token, True)     # at the bin
        place = self.s.next_command()
        self.s.finish(place.token, False, False)
        self.assertEqual(self.s.state, 'SEARCHING')
        self.assertEqual(self.s.completed, [])
        self.s.submit(self.target)                           # reported again: re-queued

    def test_claimed_pick_success_requires_confirmed_payload(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, True, False)
        self.assertEqual(self.s.state, 'ERROR')

    def test_return_navigation_failure_retains_payload(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, True, True)
        for _ in range(2):
            self.s.finish(self.s.next_command().token, False)
        self.assertEqual(self.s.state, 'ERROR')
        self.assertIs(self.s.holding, True)
        self.assertEqual(self.s.completed, [])

    def test_place_failure_is_not_completion(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, True, True)
        self.s.finish(self.s.next_command().token, True)
        for _ in range(self.s.max_pick_retries):          # still holding: drop retried
            place = self.s.next_command()
            self.assertEqual(place.operation, 'place')
            self.s.finish(place.token, False, True)
            self.assertEqual(self.s.state, 'PLACING')
        self.s.finish(self.s.next_command().token, False, True)
        self.assertEqual(self.s.state, 'ERROR')
        self.assertIs(self.s.holding, True)
        self.assertEqual(self.s.completed, [])

    def test_stop_latches_and_late_results_cannot_restart(self):
        pick = self.advance_to_pick()
        self.s.stop()
        self.assertIsNone(self.s.holding)
        self.assertFalse(self.s.finish(pick.token, True, True))
        self.assertIsNone(self.s.next_command())
        with self.assertRaises(ValueError):
            self.s.start()
        with self.assertRaises(ValueError):
            self.s.register_bin(bin_for('red', 0.0))

    def test_navigation_timeout_retains_known_payload(self):
        pick = self.advance_to_pick()
        self.s.finish(pick.token, True, True)
        self.s.next_command()
        self.s.fail('timeout')
        self.assertIs(self.s.holding, True)

    def test_arm_timeout_invalidates_payload(self):
        self.advance_to_pick()
        self.s.fail('timeout')
        self.assertIsNone(self.s.holding)

    def test_search_exhausted_rejects_new_objects(self):
        self.s.close_input()
        with self.assertRaises(ValueError):
            self.s.submit(self.target)

    def test_invalid_configuration_rejected(self):
        with self.assertRaises(ValueError):
            Pose(float('nan'), 0, 0)
        with self.assertRaises(ValueError):
            Scheduler(['red', 'red'])
        with self.assertRaises(ValueError):
            Scheduler(['red'], expected_targets=0)
        with self.assertRaises(ValueError):
            Scheduler(['red'], bins={'red': bin_for('blue', 0)})


if __name__ == '__main__':
    unittest.main()


class BinSurveyTests(unittest.TestCase):
    """Start-up survey: look round at the start for the bins before searching."""

    def make(self, **kwargs):
        options = dict(expected_targets=1, explore=True, survey_bins=True, expected_bins=3)
        options.update(kwargs)
        return Scheduler(**options)

    def test_turns_on_the_spot_until_all_bins_known(self):
        s = self.make()
        s.start()
        self.assertEqual(s.state, 'SURVEYING_BINS')
        yaws = []
        for k, color in enumerate(('red', 'green', 'blue')):
            command = s.next_command()
            self.assertEqual(command.operation, 'navigate')
            self.assertEqual((command.pose.x, command.pose.y), (0.0, 0.0))
            yaws.append(command.pose.yaw)
            s.register_bin(bin_for(color, k))
            s.finish(command.token, True)
        self.assertEqual(s.next_command().operation, 'explore')   # 3 bins: search now
        self.assertEqual(s.state, 'SEARCHING')
        self.assertAlmostEqual(yaws[1] - yaws[0], 3.14159 / 4, places=4)

    def test_at_most_one_full_turn_then_search(self):
        s = self.make()
        s.start()
        turns = 0
        while s.state == 'SURVEYING_BINS':
            command = s.next_command()
            if command.operation != 'navigate':
                break
            turns += 1
            s.finish(command.token, True)
        self.assertEqual(turns, 7)          # 8 headings with the starting one
        self.assertEqual(s.state, 'SEARCHING')

    def test_failed_turn_ends_the_survey_not_the_mission(self):
        s = self.make()
        s.start()
        command = s.next_command()
        s.finish(command.token, False)
        self.assertEqual(s.state, 'SEARCHING')
        self.assertEqual(s.next_command().operation, 'explore')

    def test_block_seen_during_survey_waits(self):
        s = self.make()
        s.start()
        s.submit(Target('a', 'red', Pose(3, 0, 0), Pose(2, 0, 0)))
        command = s.next_command()
        self.assertEqual(s.state, 'SURVEYING_BINS')
        s.register_bin(bin_for('red', 0.0))
        s.finish(command.token, True)
        for color in ('green', 'blue'):
            s.register_bin(bin_for(color, 1.0))
        self.assertEqual(s.next_command().pose, Pose(2, 0, 0))   # straight to the block
        self.assertEqual(s.state, 'NAVIGATING_TO_OBJECT')

    def test_off_by_default(self):
        s = Scheduler()
        s.start()
        self.assertEqual(s.state, 'SEARCHING')
