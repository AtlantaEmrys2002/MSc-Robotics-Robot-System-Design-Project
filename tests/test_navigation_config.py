"""Offline checks that the navigation config still matches the team's requirements.

These read the YAML / launch files only; they do not start ROS, Nav2 or slam_toolbox.
Requirement IDs refer to the Team 8 CW3 DR spreadsheet.
"""
import ast
import os
import unittest

import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'src', 'leo_rover_navigation')
CONFIG = os.path.join(PKG, 'config')
LAUNCH = os.path.join(PKG, 'launch', 'navigation.launch.py')

LIDAR_MIN_RANGE = 0.2       # RPLIDAR A2M12
MAX_ROBOT_WIDTH = 0.448     # RQ1.1.1
GAP_MARGIN = 0.100          # RQ4.2.1: gaps at least 100 mm wider than the robot


def load(name):
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)


def params(doc, *path):
    node = doc
    for key in path:
        node = node[key]
    return node['ros__parameters'] if 'ros__parameters' in node else node


def footprint_size(costmap):
    points = yaml.safe_load(costmap['footprint'])
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return max(xs) - min(xs), max(ys) - min(ys)


class Nav2ParamsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nav2 = load('nav2_params.yaml')
        cls.costmaps = {
            'local': params(cls.nav2, 'local_costmap', 'local_costmap'),
            'global': params(cls.nav2, 'global_costmap', 'global_costmap'),
        }

    def test_no_prebuilt_map_or_amcl(self):
        # RQ4.1: the robot is not given a map beforehand.
        self.assertNotIn('amcl', self.nav2)
        self.assertNotIn('map_server', self.nav2)

    def test_stuck_threshold_matches_rq4_5_1(self):
        checker = params(self.nav2, 'controller_server')['progress_checker']
        self.assertAlmostEqual(checker['required_movement_radius'], 0.05)
        self.assertAlmostEqual(checker['movement_time_allowance'], 30.0)

    def test_goal_tolerance_fits_manipulator_reach(self):
        # RQ1.2.1 / RQ1.3.1: stop within 250 mm of the target; the default 0.25 m is too loose.
        checker = params(self.nav2, 'controller_server')['general_goal_checker']
        self.assertLessEqual(checker['xy_goal_tolerance'], 0.10)

    def test_footprint_and_padding(self):
        for name, costmap in self.costmaps.items():
            with self.subTest(costmap=name):
                self.assertNotIn('robot_radius', costmap)
                _, width = footprint_size(costmap)
                self.assertLessEqual(width, MAX_ROBOT_WIDTH + 1e-9)
                # Padding on both sides must leave room in a gap 100 mm wider than the robot.
                self.assertLess(2 * costmap['footprint_padding'], GAP_MARGIN)

    def test_footprints_identical(self):
        self.assertEqual(self.costmaps['local']['footprint'], self.costmaps['global']['footprint'])

    def test_scan_sources_use_filtered_scan_and_lidar_min_range(self):
        for name, costmap in self.costmaps.items():
            scan = costmap['obstacle_layer']['scan']
            with self.subTest(costmap=name):
                self.assertEqual(scan['topic'], '/scan_filtered')
                self.assertAlmostEqual(scan['obstacle_min_range'], LIDAR_MIN_RANGE)
                self.assertAlmostEqual(scan['raytrace_min_range'], LIDAR_MIN_RANGE)
        monitor = params(self.nav2, 'collision_monitor')
        self.assertEqual(monitor['scan']['topic'].lstrip('/'), 'scan_filtered')

    def test_planner_may_plan_into_unknown_space(self):
        # Needed to drive towards unexplored areas while searching (RQ4.1.1).
        planner = params(self.nav2, 'planner_server')['GridBased']
        self.assertTrue(planner['allow_unknown'])
        self.assertTrue(self.costmaps['global']['track_unknown_space'])

    def test_consistent_base_frame_and_odometry(self):
        frames = {
            params(self.nav2, 'bt_navigator')['robot_base_frame'],
            params(self.nav2, 'behavior_server')['robot_base_frame'],
            params(self.nav2, 'collision_monitor')['base_frame_id'],
            self.costmaps['local']['robot_base_frame'],
            self.costmaps['global']['robot_base_frame'],
        }
        self.assertEqual(frames, {'base_footprint'})
        for node in ('bt_navigator', 'controller_server'):
            # LeoOS has no /odom topic; the controller would otherwise see zero speed.
            self.assertEqual(params(self.nav2, node)['odom_topic'],
                             '/wheel_odom_with_covariance', node)

    def test_speed_limits_consistent(self):
        mppi = params(self.nav2, 'controller_server')['FollowPath']
        smoother = params(self.nav2, 'velocity_smoother')
        self.assertLessEqual(mppi['vx_max'], smoother['max_velocity'][0])
        self.assertLessEqual(mppi['vx_max'], 0.4)  # Leo Rover top speed


class SlamAndFilterTests(unittest.TestCase):
    def test_slam_uses_filtered_scan_and_lidar_range(self):
        slam = params(load('slam_toolbox_params.yaml'), 'slam_toolbox')
        self.assertEqual(slam['scan_topic'], '/scan_filtered')
        self.assertAlmostEqual(slam['min_laser_range'], LIDAR_MIN_RANGE)
        self.assertEqual(slam['mode'], 'mapping')
        self.assertEqual(slam['base_frame'], 'base_footprint')

    def test_body_filter_box_covers_footprint_only(self):
        nav2 = load('nav2_params.yaml')
        length, width = footprint_size(params(nav2, 'local_costmap', 'local_costmap'))
        box = params(load('laser_filter.yaml'), 'scan_to_scan_filter_chain')['filter1']['params']
        self.assertEqual(box['box_frame'], 'base_footprint')
        self.assertGreaterEqual(box['max_x'] - box['min_x'], length)
        self.assertGreaterEqual(box['max_y'] - box['min_y'], width)
        # Must not hide obstacles in the 50 mm side clearance that RQ4.2.1 relies on.
        self.assertLess(box['max_y'] - width / 2, GAP_MARGIN / 2)


class LaunchFileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(LAUNCH) as f:
            cls.source = f.read()
        cls.tree = ast.parse(cls.source)

    def declared_args(self):
        names = set()
        for node in ast.walk(self.tree):
            if (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'DeclareLaunchArgument'
                    and node.args and isinstance(node.args[0], ast.Constant)):
                names.add(node.args[0].value)
        return names

    def test_uses_navigation_only_launch(self):
        self.assertIn("'navigation_launch.py'", self.source)
        self.assertNotIn('bringup_launch.py', self.source)
        self.assertNotIn("'map'", self.source)

    def test_expected_arguments(self):
        self.assertTrue({'use_sim_time', 'autostart', 'params_file', 'slam', 'slam_params_file',
                         'use_laser_filter', 'publish_lidar_tf'} <= self.declared_args())

    def test_config_files_referenced_exist(self):
        for name in ('nav2_params.yaml', 'slam_toolbox_params.yaml', 'laser_filter.yaml'):
            with self.subTest(file=name):
                self.assertIn(f"'{name}'", self.source)
                self.assertTrue(os.path.exists(os.path.join(CONFIG, name)))


if __name__ == '__main__':
    unittest.main()
