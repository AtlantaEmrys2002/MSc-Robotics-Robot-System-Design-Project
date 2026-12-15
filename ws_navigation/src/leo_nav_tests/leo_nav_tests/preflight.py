"""T1 pre-flight check: is the robot ready for a navigation test?

    ros2 run leo_nav_tests preflight

Checks (FAIL = fix before testing, WARN = look at it):
  * ROS_DOMAIN_ID / localhost-only settings
  * /scan arriving at >= 5 Hz (lidar driver on the NUC) and its clock offset (two computers)
  * TF odom -> base_footprint (LeoOS or ekf:=true) and base_footprint -> laser
  * how many slam_toolbox nodes run (0 = the test launch starts one, 1 = add slam:=false)
  * with --navigation (after starting a test launch): /scan_filtered, /map, map -> odom and
    the /navigate_to_pose action server
Writes ~/nav_test_results/preflight_<time>.json. Exit code 1 if anything FAILed.
Moves nothing.
"""
import argparse
import os
import sys
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from . import checks
from .checks import FAIL, PASS, WARN
from .common import line, save, spin_for


class Preflight(Node):
    """Counts messages and keeps a TF buffer while the check runs."""

    def __init__(self, scan_topic, filtered_topic):
        super().__init__('nav_test_preflight')
        self.counts = {'scan': 0, 'filtered': 0, 'map': 0}
        self.offsets = []
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, filtered_topic,
                                 lambda _m: self.bump('filtered'), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda _m: self.bump('map'), latched)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def bump(self, key):
        """Count one message."""
        self.counts[key] += 1

    def on_scan(self, msg):
        """Count a scan and its stamp offset to this computer's clock."""
        self.counts['scan'] += 1
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.offsets.append(time.time() - stamp)

    def has_tf(self, target, source):
        """True if target <- source can be looked up now."""
        try:
            self.tf.lookup_transform(target, source, Time())
            return True
        except TransformException:
            return False


def main(argv=None):
    """Run the checks and print one line per check."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duration', type=float, default=5.0, help='seconds to listen')
    parser.add_argument('--navigation', action='store_true',
                        help='also check SLAM + Nav2 (run after starting a test launch)')
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--filtered-topic', default='/scan_filtered')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--lidar-frame', default='laser')
    parser.add_argument('--min-scan-hz', type=float, default=5.0)
    parser.add_argument('--results', default='~/nav_test_results')
    args = parser.parse_args(remove_ros_args(argv or sys.argv)[1:])

    rclpy.init(args=argv)
    node = Preflight(args.scan_topic, args.filtered_topic)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    print('Listening for %.0f s ...' % args.duration, flush=True)
    spin_for(executor, args.duration)

    results = checks.judge_ros_env(os.environ)
    results.append(checks.judge_rate(node.counts['scan'] / args.duration, args.min_scan_hz,
                                     args.scan_topic))
    offsets = sorted(node.offsets)
    results.append(checks.judge_clock_offset(offsets[len(offsets) // 2] if offsets else None))
    for target, source, hint in (
            ('odom', args.base_frame, 'LeoOS odometry; if missing start the launch with ekf:=true'),
            (args.base_frame, args.lidar_frame,
             'lidar position; if missing start the launch with publish_lidar_tf:=true')):
        ok = node.has_tf(target, source)
        results.append((PASS if ok else FAIL, 'TF %s -> %s%s' % (
            target, source, '' if ok else ': missing (%s)' % hint)))
    slam = [n for n in node.get_node_names() if 'slam_toolbox' in n]
    results.append(checks.judge_slam_nodes(len(slam)))

    if args.navigation:
        results.append(checks.judge_rate(node.counts['filtered'] / args.duration, 1.0,
                                         args.filtered_topic))
        results.append((PASS if node.counts['map'] else FAIL,
                        '/map received' if node.counts['map'] else '/map: nothing received'))
        ok = node.has_tf('map', 'odom')
        results.append((PASS if ok else FAIL, 'TF map -> odom (SLAM)' + ('' if ok else ': missing')))
        ok = node.nav.wait_for_server(timeout_sec=2.0)
        results.append((PASS if ok else FAIL, 'Nav2 /navigate_to_pose' + (
            '' if ok else ': not available (autostart:=true, or press Startup in RViz)')))

    print()
    for status, note in results:
        line(status, note)
    verdict = checks.overall(results)
    print()
    line(verdict, 'pre-flight %s' % ('passed' if verdict == PASS else
                                     'passed with warnings' if verdict == WARN else 'FAILED'))
    path = save(args.results, 'preflight',
                {'verdict': verdict, 'checks': [{'status': s, 'note': n} for s, n in results]})
    print('saved', path)
    node.destroy_node()
    rclpy.try_shutdown()
    return 1 if verdict == FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
