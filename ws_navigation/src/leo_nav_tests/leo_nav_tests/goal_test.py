"""T4 single Nav2 goals: does the robot reach goals accurately?

    ros2 run leo_nav_tests goal_test
    ros2 run leo_nav_tests goal_test --goals "0.5,0,0; 1.0,0.5,90; 0,0,180"

Needs SLAM + Nav2 running (exploration_test.launch.py explore:=false autostart:=true).
Goals are given relative to where the robot is when the test starts: x forward, y left (m),
yaw in degrees. The default set stays within about 1 m ahead and 0.5 m to the left and ends
back at the start; clear that area first. For each goal it waits for Nav2, then measures
the position and heading error from TF (map -> base_footprint).

Pass (per goal): Nav2 succeeded, position error <= --xy-tol (0.05 m, Nav2 xy_goal_tolerance),
heading error <= --yaw-tol (0.15 rad). The tape-measure check of T4 is still worth doing
once: TF shows where SLAM thinks the robot is.
Writes ~/nav_test_results/goal_test_<time>.json/.csv. Ctrl+C cancels the current goal.
"""
import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from . import checks
from .checks import FAIL, PASS
from .common import PoseSource, confirm, line, save, spin_for

DEFAULT_GOALS = '0.5,0,0; 1.0,0,0; 1.0,0.5,90; 0.5,0.5,180; 0,0,0'


def goal_msg(frame, pose, stamp):
    """NavigateToPose goal for a map pose (x, y, yaw)."""
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = frame
    goal.pose.header.stamp = stamp
    goal.pose.pose.position.x, goal.pose.pose.position.y = pose[0], pose[1]
    goal.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
    goal.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
    return goal


def wait(executor, future, timeout):
    """Spin until the future is done; False on timeout."""
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > end:
            return False
        executor.spin_once(timeout_sec=0.1)
    return True


def main(argv=None):
    """Send the goals one by one and judge each."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goals', default=DEFAULT_GOALS,
                        help='"x,y,yaw_deg; ..." relative to the start pose')
    parser.add_argument('--xy-tol', type=float, default=0.05)
    parser.add_argument('--yaw-tol', type=float, default=0.15)
    parser.add_argument('--timeout', type=float, default=120.0, help='seconds per goal')
    parser.add_argument('--settle', type=float, default=1.0, help='seconds before measuring')
    parser.add_argument('--frame', default='map')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--yes', action='store_true', help='do not ask before moving')
    parser.add_argument('--results', default='~/nav_test_results')
    args = parser.parse_args(remove_ros_args(argv or sys.argv)[1:])
    goals = checks.parse_goals(args.goals)

    rclpy.init(args=argv)
    node = Node('nav_test_goals')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    poses = PoseSource(node, args.frame, args.base_frame)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    start = None
    end = time.monotonic() + 10.0
    while start is None and time.monotonic() < end:
        spin_for(executor, 0.2)
        start = poses.get()
    if start is None:
        line(FAIL, 'no TF %s -> %s: is SLAM running?' % (args.frame, args.base_frame))
        return 1
    if not client.wait_for_server(timeout_sec=10.0):
        line(FAIL, 'Nav2 /navigate_to_pose not available')
        return 1
    print('Start pose (%s): x %.2f  y %.2f  yaw %.0f deg' % (
        args.frame, start[0], start[1], math.degrees(start[2])))
    for i, (dx, dy, dyaw) in enumerate(goals, 1):
        print('  goal %d: %.2f m forward, %.2f m left, turn %.0f deg' % (
            i, dx, dy, math.degrees(dyaw)))
    if not confirm('The robot will drive to these goals. Area clear and someone at the robot?',
                   args.yes):
        print('Cancelled.')
        return 1

    rows, statuses = [], []
    handle = None
    try:
        for i, rel in enumerate(goals, 1):
            target = checks.relative_goal(start, *rel)
            print('\nGoal %d/%d -> (%.2f, %.2f, %.0f deg)' % (
                i, len(goals), target[0], target[1], math.degrees(target[2])), flush=True)
            t0 = time.monotonic()
            sent = client.send_goal_async(goal_msg(args.frame, target,
                                                   node.get_clock().now().to_msg()))
            ok = wait(executor, sent, 10.0) and sent.result().accepted
            succeeded = False
            if ok:
                handle = sent.result()
                result = handle.get_result_async()
                if wait(executor, result, args.timeout):
                    succeeded = result.result().status == GoalStatus.STATUS_SUCCEEDED
                else:
                    handle.cancel_goal_async()
                    spin_for(executor, 1.0)
                handle = None
            duration = time.monotonic() - t0
            spin_for(executor, args.settle)
            actual = poses.get()
            status, dist, dyaw, note = checks.judge_goal(
                succeeded, target, actual, args.xy_tol, args.yaw_tol)
            if not ok:
                note = 'goal rejected or not acknowledged'
            statuses.append(status)
            line(status, 'goal %d: error %s, heading %s, %.1f s %s' % (
                i, '-' if dist is None else '%.0f mm' % (dist * 1000),
                '-' if dyaw is None else '%.1f deg' % math.degrees(dyaw), duration, note))
            rows.append([i, *('%.3f' % v for v in target), succeeded,
                         *(('%.3f' % v) for v in (actual or (float('nan'),) * 3)),
                         '' if dist is None else '%.4f' % dist,
                         '' if dyaw is None else '%.4f' % dyaw, '%.1f' % duration, status, note])
    except KeyboardInterrupt:
        if handle is not None:
            handle.cancel_goal_async()
            spin_for(executor, 1.0)
        print('\nInterrupted: goal cancelled.')

    passed = statuses.count(PASS)
    verdict = PASS if statuses and passed == len(goals) else FAIL
    print()
    line(verdict, 'T4: %d of %d goals passed' % (passed, len(goals)))
    path = save(args.results, 'goal_test',
                {'verdict': verdict, 'passed': passed, 'goals': len(goals),
                 'xy_tol': args.xy_tol, 'yaw_tol': args.yaw_tol},
                rows, ['goal', 'goal_x', 'goal_y', 'goal_yaw', 'nav2_succeeded', 'x', 'y', 'yaw',
                       'error_m', 'heading_error_rad', 'time_s', 'status', 'note'])
    print('saved', path)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if verdict == PASS else 1


if __name__ == '__main__':
    sys.exit(main())
