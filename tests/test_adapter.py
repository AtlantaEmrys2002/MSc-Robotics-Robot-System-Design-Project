"""Callback contract tests with ROS imports stubbed, not ROS runtime tests."""
import importlib
import sys
import time
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

from leo_task_scheduler.core import Bin, Pose, Scheduler, Target


class _StubNode:
    """Like rclpy.node.Node, `handle` is read-only (assigning it raises AttributeError)."""

    @property
    def handle(self):
        return None


def load_adapter():
    definitions = {
        'rclpy': {},
        'rclpy.node': {'Node': _StubNode},
        'rclpy.signals': {'SignalHandlerOptions': Mock()},
        'rclpy.action': {'ActionClient': Mock()},
        'rclpy.clock': {'Clock': Mock(), 'ClockType': Mock()},
        'rclpy.parameter': {'Parameter': Mock()},
        'rclpy.time': {'Time': Mock()},
        'tf2_ros': {'Buffer': Mock(), 'TransformException': type('TransformException',
                                                                 (Exception,), {}),
                    'TransformListener': Mock()},
        'leo_task_interfaces.msg': {'Target': Mock()},
        'action_msgs.msg': {'GoalStatus': SimpleNamespace(STATUS_SUCCEEDED=4)},
        'geometry_msgs.msg': {'PoseStamped': Mock()},
        'leo_task_interfaces.action': {'ManipulateObject': Mock()},
        'leo_task_interfaces.srv': {'SubmitTarget': Mock(), 'RegisterBin': Mock()},
        'nav2_msgs.action': {'NavigateToPose': Mock()},
        'std_msgs.msg': {'String': Mock(), 'Bool': Mock(side_effect=lambda data: data),
                         'Empty': Mock()},
        'std_srvs.srv': {'Trigger': Mock()},
    }
    modules = {}
    for name, attrs in definitions.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        modules[name] = module
    with patch.dict(sys.modules, modules):
        return importlib.import_module('leo_task_scheduler.node')


adapter = load_adapter()


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.node = adapter.SchedulerNode.__new__(adapter.SchedulerNode)
        self.node.core = Scheduler(['red'], {'red': Bin('red', Pose(0, 0, 0), Pose(0.3, 0, 0))},
                                   explore=False)
        self.node.core.submit(Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0)))
        self.node.core.start()
        self.command = self.node.core.next_command()
        self.node.command = self.command
        self.node.sending = True
        self.node.goal_handle = None
        self.node.cancel_requested = False
        self.node.get_logger = Mock(return_value=Mock())
        self.node.time_limit, self.node.started_at = 0.0, None
        self.node.explore_paused_on_halt = False
        self.node.explore_pub = Mock()

    def test_stop_during_acceptance_cancels_late_goal(self):
        self.node.core.stop()
        handle = Mock(accepted=True)
        future = Mock()
        future.result.return_value = handle
        self.node.goal_response(future, self.command)
        handle.cancel_goal_async.assert_called_once()
        handle.get_result_async.assert_not_called()
        self.assertEqual(self.node.core.state, 'STOPPED')

    def test_rejected_goal_uses_bounded_navigation_retry(self):
        future = Mock()
        future.result.return_value = Mock(accepted=False)
        self.node.goal_response(future, self.command)
        self.assertIsNone(self.node.command)
        self.assertEqual(self.node.core.next_command().operation, 'navigate')

    def test_accepted_goal_registers_result_callback(self):
        future = Mock()
        handle = Mock(accepted=True)
        future.result.return_value = handle
        self.node.goal_response(future, self.command)
        handle.get_result_async.return_value.add_done_callback.assert_called_once()
        self.assertIs(self.node.goal_handle, handle)

    def test_old_success_result_cannot_resume_stopped_mission(self):
        self.node.core.stop()
        future = Mock()
        future.result.return_value = SimpleNamespace(status=4, result=SimpleNamespace())
        self.node.action_result(future, self.command)
        self.assertEqual(self.node.core.state, 'STOPPED')

    def test_cancellation_is_only_requested_once(self):
        self.node.goal_handle = Mock()
        self.node.cancel()
        self.node.cancel()
        self.node.goal_handle.cancel_goal_async.assert_called_once()

    def test_action_timeout_halts_and_requests_cancel(self):
        self.node.goal_handle = Mock()
        self.node.deadline = 0.0
        self.node.dispatch()
        self.assertEqual(self.node.core.state, 'ERROR')
        self.node.goal_handle.cancel_goal_async.assert_called_once()

    def test_wrong_frame_and_stale_timestamp_rejected(self):
        self.node.frame = 'map'
        self.node.max_age = 30.0
        self.node.get_clock = Mock()
        self.node.get_clock.return_value.now.return_value.nanoseconds = 100_000_000_000
        pose = SimpleNamespace(header=SimpleNamespace(
            frame_id='camera', stamp=SimpleNamespace(sec=99, nanosec=0)))
        with self.assertRaises(ValueError):
            self.node.check_stamp(pose)
        pose.header.frame_id = 'map'
        self.node.check_stamp(pose)
        pose.header.stamp.sec = 1
        with self.assertRaises(ValueError):
            self.node.check_stamp(pose)



class MissionAdapterTests(unittest.TestCase):
    """explore / pause_explore / shutdown are completed by the adapter itself."""

    def make_node(self, **options):
        node = adapter.SchedulerNode.__new__(adapter.SchedulerNode)
        node.core = Scheduler(['red'], expected_targets=1, **options)
        node.command = None
        node.goal_handle = None
        node.sending = False
        node.cancel_requested = False
        node.explore_paused_on_halt = False
        node.bin_wait_since = None
        node.bin_wait = 60.0
        node.shutdown_enabled = False
        node.pause_settle = 0.0
        node.settle_until = 0.0
        node.look_until = 0.0
        node.server_timeout = 10.0
        node.time_limit, node.started_at = 1200.0, None
        node.explore_pub = Mock()
        node.shutdown_pub = Mock()
        node.get_logger = Mock(return_value=Mock())
        return node

    def test_explore_and_pause_publish_resume_flag(self):
        node = self.make_node()
        node.core.start()
        node.dispatch()
        node.explore_pub.publish.assert_called_with(True)
        self.assertTrue(node.core.exploring)
        self.assertIsNone(node.command)
        node.core.submit(Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0)))
        node.dispatch()
        node.explore_pub.publish.assert_called_with(False)
        self.assertTrue(node.core.exploring)   # still settling: no Nav2 goal yet
        self.assertEqual(node.command.operation, 'pause_explore')
        node.dispatch()
        self.assertFalse(node.core.exploring)
        self.assertIsNone(node.command)

    def test_pause_waits_for_settle_time(self):
        node = self.make_node()
        node.pause_settle = 30.0
        node.core.start()
        node.dispatch()
        node.core.submit(Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0)))
        node.dispatch()
        node.dispatch()
        self.assertTrue(node.core.exploring)
        node.settle_until = 0.0
        node.dispatch()
        self.assertFalse(node.core.exploring)

    def test_stale_queued_target_is_dropped_not_error(self):
        node = self.make_node(explore=False)
        node.core.register_bin(Bin('red', Pose(0, 0, 0), Pose(0.3, 0, 0)))
        node.core.start()
        node.core.submit(Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0)))
        node.targets = {'a': SimpleNamespace(object_pose=1, approach_pose=2, object_id='a')}
        node.check_stamp = Mock(side_effect=ValueError('stale'))
        node.server_timeout = 10.0
        node.dispatch()
        self.assertEqual(node.core.state, 'SEARCHING')
        self.assertEqual(node.core.dropped, ['a'])
        self.assertIsNone(node.command)
        self.assertNotIn('a', node.targets)
        node.core.submit(Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0)))  # reported again

    def test_halt_pauses_exploration_once(self):
        node = self.make_node()
        node.core.start()
        node.dispatch()
        node.core.stop()
        node.dispatch()
        node.dispatch()
        self.assertEqual(node.explore_pub.publish.call_args_list[-1].args, (False,))
        self.assertEqual(node.explore_pub.publish.call_count, 2)

    def test_shutdown_only_published_when_enabled(self):
        for enabled in (False, True):
            node = self.make_node(explore=False)
            node.shutdown_enabled = enabled
            node.core.state, node.core.outcome = 'SHUTTING_DOWN', 'all_delivered'
            node.dispatch()
            self.assertEqual(node.core.state, 'COMPLETED')
            self.assertEqual(node.shutdown_pub.publish.called, enabled)

    def test_waiting_for_bin_times_out(self):
        node = self.make_node(explore=False)
        node.core.active = Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0))
        node.core.state, node.core.holding = 'WAITING_FOR_BIN', True
        node.core._look_turns = 7          # already looked all round
        node.dispatch()
        self.assertEqual(node.core.state, 'WAITING_FOR_BIN')
        node.bin_wait_since -= 61.0
        node.dispatch()
        self.assertEqual(node.core.state, 'ERROR')
        self.assertIs(node.core.holding, True)

    def test_look_around_dwells_before_next_turn(self):
        import time as _time
        node = self.make_node(explore=False)
        node.core.active = Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0))
        node.core.state, node.core.holding = 'WAITING_FOR_BIN', True
        node.look_until = _time.monotonic() + 5.0       # just finished a turn
        node.dispatch()
        self.assertIsNone(node.command)                 # still looking this way
        node.look_until = 0.0
        node.nav = Mock()
        node.nav.server_is_ready.return_value = False   # stop before sending the goal
        node.dispatch()
        self.assertEqual(node.command.operation, 'navigate')   # next 45 degree turn

    def test_register_bin_service_validates_pose(self):
        node = self.make_node()
        node.read_pose = Mock(side_effect=[Pose(-0.5, 0, 0), Pose(-0.2, 0, 3.14)])
        response = node.register_bin(SimpleNamespace(color='red', bin_pose=1, approach_pose=2),
                                     SimpleNamespace())
        self.assertTrue(response.accepted)
        self.assertIn('red', node.core.bins)
        node.read_pose = Mock(side_effect=ValueError('stale'))
        response = node.register_bin(SimpleNamespace(color='red', bin_pose=1, approach_pose=2),
                                     SimpleNamespace())
        self.assertFalse(response.accepted)

class TimeLimitTests(unittest.TestCase):
    """C2: the mission stops when the 20 min limit is reached."""

    def make(self):
        return MissionAdapterTests.make_node(MissionAdapterTests(), explore=False)

    def test_time_limit_stops_mission_and_cancels(self):
        node = self.make()
        node.core.register_bin(Bin('red', Pose(0, 0, 0), Pose(0.3, 0, 0)))
        node.core.start()
        node.core.submit(Target('a', 'red', Pose(2, 0, 0), Pose(1, 0, 0)))
        node.started_at = time.monotonic() - 1201.0
        node.goal_handle = Mock()
        node.cancel_requested = False
        node.dispatch()
        self.assertEqual((node.core.state, node.core.outcome), ('COMPLETED', 'time_limit'))
        node.goal_handle.cancel_goal_async.assert_called_once()
        node.explore_pub.publish.assert_called_with(False)

    def test_before_time_limit_nothing_happens(self):
        node = self.make()
        node.core.start()
        node.started_at = time.monotonic() - 10.0
        node.dispatch()
        self.assertEqual(node.core.state, 'SEARCHING')

    def test_zero_disables_limit(self):
        node = self.make()
        node.core.start()
        node.time_limit = 0.0
        node.started_at = time.monotonic() - 1e6
        node.dispatch()
        self.assertEqual(node.core.state, 'SEARCHING')


if __name__ == '__main__':
    unittest.main()
