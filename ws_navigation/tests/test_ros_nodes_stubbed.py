"""Callback tests for explorer_node and mock_world with ROS imports stubbed (no ROS runtime)."""
import importlib
import math
import sys
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

from leo_task_scheduler.exploration import ExplorerLogic
from leo_task_scheduler.frontier_exploration import FrontierExplorer, Grid


class TransformException(Exception):
    pass


class FakeTime:
    """Minimal rclpy.time.Time: seconds stored as nanoseconds."""

    def __init__(self, nanoseconds=0, seconds=0.0):
        self.nanoseconds = int(nanoseconds or seconds * 1e9)

    @classmethod
    def from_msg(cls, msg):
        return cls(seconds=msg.sec + msg.nanosec * 1e-9)

    def to_msg(self):
        return SimpleNamespace(sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)


class _StubNode:
    """Like rclpy.node.Node, `handle` is read-only (assigning it raises AttributeError)."""

    @property
    def handle(self):
        return None


def load(module_name):
    definitions = {
        'rclpy': {},
        'rclpy.node': {'Node': _StubNode},
        'rclpy.signals': {'SignalHandlerOptions': Mock()},
        'rclpy.action': {'ActionClient': Mock(), 'ActionServer': Mock(),
                         'CancelResponse': Mock(), 'GoalResponse': Mock()},
        'rclpy.clock': {'Clock': Mock(), 'ClockType': Mock()},
        'rclpy.qos': {'DurabilityPolicy': Mock(), 'QoSProfile': Mock(),
                      'ReliabilityPolicy': Mock()},
        'rclpy.time': {'Time': FakeTime},
        'rclpy.duration': {'Duration': Mock()},
        'rclpy.callback_groups': {'ReentrantCallbackGroup': Mock()},
        'rclpy.executors': {'MultiThreadedExecutor': Mock()},
        'action_msgs.msg': {'GoalStatus': SimpleNamespace(STATUS_SUCCEEDED=4)},
        'geometry_msgs.msg': {'PoseStamped': Mock(), 'TransformStamped': Mock(),
                              'Point': Mock()},
        'nav2_msgs.action': {'NavigateToPose': Mock()},
        'nav_msgs.msg': {'OccupancyGrid': Mock(), 'Path': Mock()},
        'std_msgs.msg': {'Bool': Mock(), 'Empty': Mock(), 'String': Mock()},
        'sensor_msgs.msg': {'PointCloud2': Mock(), 'PointField': Mock()},
        'std_srvs.srv': {'Trigger': Mock()},
        'tf2_ros': {'Buffer': Mock(), 'TransformListener': Mock(),
                    'TransformBroadcaster': Mock(), 'TransformException': TransformException},
        'leo_task_interfaces.action': {'ManipulateObject': Mock()},
        'visualization_msgs.msg': {'Marker': Mock(), 'MarkerArray': Mock()},
        'leo_task_interfaces.msg': {'Target': Mock(), 'DetectionArray': Mock(),
                                    'Detection': Mock(), 'HSV': Mock()},
        'leo_task_interfaces.srv': {'SubmitTarget': Mock(), 'RegisterBin': Mock()},
    }
    modules = {}
    for name, attrs in definitions.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        modules[name] = module
    with patch.dict(sys.modules, modules):
        sys.modules.pop(module_name, None)
        return importlib.import_module(module_name)


explorer_node = load('leo_task_scheduler.explorer_node')
mock_world = load('leo_task_scheduler.mock_world')
bridge = load('leo_task_scheduler.perception_bridge')

OPEN = Grid(3, 2, 1.0, 0, 0, (0, 0, -1, 0, 0, -1))
CLOSED = Grid(2, 2, 1.0, 0, 0, (0, 0, 0, 0))


class ExplorerNodeTests(unittest.TestCase):
    def setUp(self):
        n = explorer_node.ExplorerNode.__new__(explorer_node.ExplorerNode)
        n.logic = ExplorerLogic(FrontierExplorer(robot_radius_m=0, min_frontier_cells=1),
                                empty_maps_required=1)
        n.frame, n.base_frame = 'map', 'base_footprint'
        n.grid, n.map_id, n.map_received = OPEN, 1, 0.0
        n.map_max_age, n.goal_timeout, n.server_timeout = 1e9, 90.0, 10.0
        n.token, n.goal_handle, n.goal_sent_at = 0, None, None
        n.report_pending = n.report_in_flight = False
        n.last_warning = ''
        n.nav = Mock()
        n.nav.server_is_ready.return_value = True
        n.done_client = Mock()
        n.status_pub = Mock()
        n.get_logger = Mock(return_value=Mock())
        n.get_clock = Mock()
        n.robot_pose = Mock(return_value=(0.5, 0.5, 0.0))
        n.marker_period, n.last_markers = 0.0, 0.0
        self.n = n

    def test_does_nothing_until_resumed(self):
        self.n.tick()
        self.n.nav.send_goal_async.assert_not_called()

    def test_resume_sends_frontier_goal(self):
        self.n.on_resume(SimpleNamespace(data=True))
        self.n.tick()
        self.n.nav.send_goal_async.assert_called_once()
        self.assertEqual(self.n.token, 1)

    def test_pause_cancels_goal_and_ignores_late_result(self):
        self.n.on_resume(SimpleNamespace(data=True))
        self.n.tick()
        self.n.goal_handle = Mock()
        handle = self.n.goal_handle
        self.n.on_resume(SimpleNamespace(data=False))
        handle.cancel_goal_async.assert_called_once()
        self.n.finish_goal(1, False, 'canceled')      # old token
        self.assertEqual(self.n.logic.failures, 0)

    def test_search_exhausted_reported_to_scheduler_once(self):
        self.n.grid = CLOSED
        self.n.on_resume(SimpleNamespace(data=True))
        self.n.done_client.service_is_ready.return_value = True
        self.n.tick()
        self.assertTrue(self.n.logic.done)
        self.n.tick()
        self.n.done_client.call_async.assert_called_once()
        callback = self.n.done_client.call_async.return_value.add_done_callback.call_args.args[0]
        callback(Mock(result=Mock(return_value=SimpleNamespace(success=True, message=''))))
        self.assertFalse(self.n.report_pending)

    def test_goal_timeout_counts_as_unreachable(self):
        self.n.on_resume(SimpleNamespace(data=True))
        self.n.tick()
        self.n.goal_handle = Mock()
        self.n.goal_sent_at = -1e9
        self.n.tick()
        self.assertEqual(self.n.logic.failures, 1)
        self.assertEqual(len(self.n.logic.explorer.blacklist), 1)

    def test_missing_tf_waits_instead_of_failing(self):
        self.n.robot_pose = Mock(side_effect=TransformException('no tf'))
        self.n.on_resume(SimpleNamespace(data=True))
        self.n.tick()
        self.n.nav.send_goal_async.assert_not_called()
        self.assertFalse(self.n.logic.done)


class NodeHandleRegressionTests(unittest.TestCase):
    def test_nodes_do_not_assign_rclpy_node_handle(self):
        # rclpy.node.Node.handle is read-only; assigning it crashed the nodes at startup.
        import os
        import re
        package = os.path.join(os.path.dirname(__file__), '..', 'src', 'leo_task_scheduler',
                               'leo_task_scheduler')
        for name in ('node.py', 'explorer_node.py', 'mock_world.py'):
            with open(os.path.join(package, name)) as f:
                self.assertIsNone(re.search(r'self\.handle\b', f.read()), name)
        with self.assertRaises(AttributeError):
            _StubNode().handle = None


class MockWorldImportTests(unittest.TestCase):
    def test_module_defines_node_and_main(self):
        self.assertTrue(hasattr(mock_world, 'MockWorld'))
        self.assertTrue(callable(mock_world.main))

    def test_fake_nav_motion_turns_drives_and_ends_at_goal(self):
        from math import pi
        n = mock_world.MockWorld.__new__(mock_world.MockWorld)
        n.speed, n.turn_rate = 0.5, 1.5
        poses = n.plan_motion(0.0, 0.0, 0.0, [(0.0, 2.0)], pi, 0.1)
        x, y, yaw = poses[-1]
        self.assertAlmostEqual((x, y), (0.0, 2.0))
        self.assertAlmostEqual(yaw % (2 * pi), pi)
        steps = [abs(b[1] - a[1]) for a, b in zip(poses, poses[1:])]
        self.assertLessEqual(max(steps), 0.05 + 1e-9)          # 0.5 m/s * 0.1 s
        self.assertAlmostEqual(poses[0][:2], (0.0, 0.0))       # turns on the spot first
        # turn in place only (look-around): no translation
        spin = n.plan_motion(1.0, 1.0, 0.0, [(1.0, 1.0)], pi / 4, 0.1)
        self.assertTrue(all(abs(px - 1.0) < 1e-9 and abs(py - 1.0) < 1e-9
                            for px, py, _ in spin))
        self.assertAlmostEqual(spin[-1][2], pi / 4)
        # several waypoints: passes through each corner, ends at the goal
        bend = n.plan_motion(0.0, 0.0, 0.0, [(1.0, 0.0), (1.0, 1.0)], 0.0, 0.1)
        self.assertTrue(any(abs(px - 1.0) < 1e-9 and abs(py) < 1e-9 for px, py, _ in bend))
        self.assertAlmostEqual(bend[-1][:2], (1.0, 1.0))



def transform(x=0.0, y=0.0, z=0.0, yaw=0.0):
    from math import cos, sin
    return SimpleNamespace(translation=SimpleNamespace(x=x, y=y, z=z),
                           rotation=SimpleNamespace(x=0.0, y=0.0, z=sin(yaw / 2), w=cos(yaw / 2)))


class PerceptionBridgeTests(unittest.TestCase):
    def test_apply_transform_matches_rotation_then_translation(self):
        from math import pi
        x, y, z = bridge.apply_transform(transform(1.0, 2.0, 0.5, pi / 2), 1.0, 0.0, 0.3)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 3.0)
        self.assertAlmostEqual(z, 0.8)
        # camera optical frame (z forward, x right) mounted facing +x on the robot
        from math import sqrt
        q = SimpleNamespace(x=-0.5, y=0.5, z=-0.5, w=0.5)
        t = SimpleNamespace(translation=SimpleNamespace(x=0.0, y=0.0, z=0.0), rotation=q)
        fx, fy, fz = bridge.apply_transform(t, 0.0, 0.0, 2.0)   # 2 m in front of the lens
        self.assertAlmostEqual((fx, fy, fz), (2.0, 0.0, 0.0))
        self.assertAlmostEqual(sqrt(fx * fx + fy * fy + fz * fz), 2.0)

    def make(self):
        from leo_task_scheduler.approach import ApproachConfig
        from leo_task_scheduler.tracking import DetectionTracker
        n = bridge.PerceptionBridge.__new__(bridge.PerceptionBridge)
        n.frame, n.base_frame, n.tf_timeout = 'map', 'base_footprint', 0.2
        from leo_task_scheduler.colour import HueClassifier
        n.tracker = DetectionTracker(min_hits=2)
        n.classifier = HueClassifier()
        n.default_frame = 'base_link'
        n.bin_types = {'bin'}
        n.centre_offset = {'bin': 0.10, 'block': 0.0}
        n.block_cfg = ApproachConfig(arm_x_m=0.2, keepout_radius_m=0.1)
        n.bin_cfg = n.block_cfg
        n.tf_buffer = Mock()
        n.tf_buffer.lookup_transform.return_value = SimpleNamespace(transform=transform(1.0, 0.0))
        n.submit, n.register = Mock(), Mock()
        n.warned = set()
        n.stats = {'frames': 0, 'tf_failures': 0}
        n.waiting = []
        n.get_logger = Mock(return_value=Mock())
        n.get_clock = Mock()
        n.get_clock.return_value.now.return_value.nanoseconds = 10 * 10**9
        size = 80
        n.grid = Grid(size, size, 0.05, -1.0, -2.0, tuple([0] * size * size))
        from leo_task_scheduler.colour_keys import ColourKeys
        n.keys = ColourKeys()
        n.bins_shown = {}
        n.bin_refresh_period = 1.0
        n.obstacle_radius = {'bin': 0.05, 'block': 0.05}
        n.obstacle_spacing, n.obstacle_height = 0.025, 0.1
        n.target_pub, n.colour_pub, n.obstacle_pub = Mock(), Mock(), Mock()
        return n

    def detections(self, type_='Cube', h=14.0, x=1.0, n=1, frame='base_link', sec=9):
        """Millicent's format: {color: {h,s,v}, position: {x,y,z}, type}."""
        det = SimpleNamespace(color=SimpleNamespace(h=h, s=200.0, v=200.0), type=type_,
                              position=SimpleNamespace(x=x, y=0.0, z=0.0))
        header = SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=sec, nanosec=0))
        return SimpleNamespace(header=header, detections=[det] * n)

    def test_detections_transformed_and_tracked(self):
        n = self.make()
        n.on_detections(self.detections(n=2))
        self.assertEqual(len(n.tracker.blocks), 1)
        self.assertAlmostEqual(n.tracker.blocks[0].x, 2.0)        # 1 m + robot offset 1 m

    def test_confirmed_bins_and_blocks_become_costmap_obstacles(self):
        """A bin lower than the lidar plane is not in the map: Nav2 gets it as points."""
        n = self.make()
        n.on_detections(self.detections(type_='Bin', h=120.0, x=1.0, n=1))
        self.assertEqual(n.obstacle_points((0.0, 0.0)), [])       # not confirmed yet
        n.on_detections(self.detections(type_='Bin', h=120.0, x=1.0, n=2))
        bin_track = next(iter(n.tracker.bins.values()))
        points = n.obstacle_points((0.0, 0.0))
        self.assertIn((bin_track.x, bin_track.y), points)
        self.assertTrue(all(math.hypot(x - bin_track.x, y - bin_track.y) <= 0.05 + 1e-9
                            for x, y in points))
        self.assertGreater(len(points), 8)
        # The robot standing on it: cannot be real, must not trap the robot.
        self.assertEqual(n.obstacle_points((bin_track.x + 0.1, bin_track.y)), [])
        n.publish_obstacles((0.0, 0.0))
        n.obstacle_pub.publish.assert_called_once()
        n.obstacle_radius['bin'] = 0.0                            # disabled
        self.assertEqual(n.obstacle_points((0.0, 0.0)), [])

    def test_bin_surface_moved_to_its_centre(self):
        # A bin's front wall seen 1 m ahead: its centre is bin_centre_offset_m further on.
        n = self.make()
        n.on_detections(self.detections(type_='Bin', h=118.0, x=1.0, n=2))
        track = next(iter(n.tracker.bins.values()))
        self.assertAlmostEqual(track.x, 2.0 + 0.10)

    def test_confirmed_block_reported_with_parking_pose(self):
        n = self.make()
        n.on_detections(self.detections(n=2))
        n.report()
        n.submit.call_async.assert_called_once()
        n.register.call_async.assert_not_called()

    def test_bins_registered_by_colour_name_at_once(self):
        # Red / green / blue (OpenCV hue 0 / 60 / 120): each bin is registered under its
        # name as soon as it is confirmed, before any block is seen.
        n = self.make()
        bridge.RegisterBin.Request.reset_mock()
        for h, x in ((178.0, 0.6), (61.0, 1.2), (118.0, 1.8)):
            n.on_detections(self.detections(type_='Bin', h=h, x=x, n=2))
        n.report()
        names = sorted(c.kwargs['color'] for c in bridge.RegisterBin.Request.call_args_list)
        self.assertEqual(names, ['blue', 'green', 'red'])
        n.submit.call_async.assert_not_called()

    def test_block_submitted_under_its_colour_name(self):
        n = self.make()
        bridge.Target.reset_mock()
        n.on_detections(self.detections(h=3.0, n=2))     # a red block
        n.report()
        self.assertEqual(bridge.Target.call_args_list[0].kwargs['color'], 'red')

    def test_unnamed_colour_block_keeps_its_track_id(self):
        n = self.make()
        bridge.Target.reset_mock()
        n.on_detections(self.detections(h=30.0, n=2))    # yellow: not one of the colours
        n.report()
        kwargs = bridge.Target.call_args_list[0].kwargs
        self.assertEqual(kwargs['color'], kwargs['object_id'])

    def test_missing_tf_skips_detection(self):
        n = self.make()
        n.tf_buffer.lookup_transform.side_effect = TransformException('no tf')
        n.on_detections(self.detections(n=3, sec=10))     # TF not there yet: kept
        self.assertEqual(n.tracker.blocks, [])
        self.assertEqual(len(n.waiting), 1)
        n.tf_buffer.lookup_transform.side_effect = None    # TF arrives: frame is used
        n.report()
        self.assertEqual(len(n.tracker.blocks), 1)
        self.assertEqual(n.waiting, [])

    def test_frame_waiting_too_long_for_tf_is_dropped(self):
        n = self.make()
        n.tf_buffer.lookup_transform.side_effect = TransformException('no tf')
        n.on_detections(self.detections(n=3, sec=9))      # 1 s old > tf_timeout 0.2 s
        self.assertEqual((n.waiting, n.tracker.blocks), ([], []))
        self.assertEqual(n.stats['tf_failures'], 1)

    def test_unreachable_target_not_reported(self):
        n = self.make()
        size = 80
        n.grid = Grid(size, size, 0.05, -1.0, -2.0, tuple([100] * size * size))
        n.on_detections(self.detections(n=2))
        n.report()
        n.submit.call_async.assert_not_called()
        self.assertTrue(any(k.startswith('approach:') for k in n.warned))

    def test_shape_and_colour_group_reach_the_scheduler(self):
        n = self.make()
        n.on_detections(self.detections(type_='Pyramid', n=2))
        track = n.tracker.blocks[0]
        self.assertEqual((track.color, track.shape), ('hue_014', 'Pyramid'))

    def test_bin_type_and_matching_colour(self):
        n = self.make()
        n.on_detections(self.detections(type_='Bin', h=16.0, n=2))
        n.on_detections(self.detections(type_='Cube', h=13.0, x=2.0, n=2))
        self.assertEqual([b.color for b in n.tracker.bins.values()], ['hue_016'])
        self.assertEqual(n.tracker.blocks[0].color, 'hue_016')  # same group as its bin

    def test_unstamped_detections_use_latest_tf(self):
        n = self.make()
        n.on_detections(self.detections(sec=0, n=2))
        self.assertEqual(len(n.tracker.blocks), 1)
        self.assertIn('nostamp', n.warned)


if __name__ == '__main__':
    unittest.main()
