"""T7 stuck recovery (RQ4.5 / RQ4.5.1): does Nav2 start recovering within 30 s?

    ros2 run leo_nav_tests recovery_test               # one attempt, goal 2 m ahead
    ros2 run leo_nav_tests recovery_test --distance 1.5

Needs SLAM + Nav2 running (exploration_test.launch.py explore:=false autostart:=true).
Sends a goal straight ahead. Once the robot moves, block it with boxes in front and at the
sides (leave room to turn or back up; the robot cannot see behind itself). The script
tracks when the robot last moved 5 cm (Nav2's progress checker: 5 cm in 30 s) and when the
first recovery starts:
  * the controller gives up (follow_path goal aborted), or
  * a Nav2 behaviour runs (spin, backup, drive_on_heading, wait).
Pass: recovery starts within 30 s (+5 s for the behaviour tree) of the last progress.
Run it 4 times; RQ4.5.1 needs at least 3 passes. Ctrl+C cancels the goal.
Writes ~/nav_test_results/recovery_test_<time>.json.
"""
import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from . import checks
from .checks import FAIL, PASS
from .common import PoseSource, confirm, line, save, spin_for
from .goal_test import goal_msg, wait

BEHAVIOURS = ('spin', 'backup', 'drive_on_heading', 'wait')
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)


def main(argv=None):
    """One recovery attempt."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--distance', type=float, default=2.0, help='goal ahead (m)')
    parser.add_argument('--limit', type=float, default=30.0)
    parser.add_argument('--grace', type=float, default=5.0)
    parser.add_argument('--radius', type=float, default=0.05)
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--frame', default='map')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--yes', action='store_true')
    parser.add_argument('--results', default='~/nav_test_results')
    args = parser.parse_args(remove_ros_args(argv or sys.argv)[1:])

    rclpy.init(args=argv)
    node = Node('nav_test_recovery')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    poses = PoseSource(node, args.frame, args.base_frame)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    events = []          # (monotonic time, description)

    seen = {}            # (action, goal id) -> last status; only changes count as events

    def watch(name, aborted_only):
        def callback(msg):
            for st in msg.status_list:
                key = (name, bytes(st.goal_info.goal_id.uuid))
                old = seen.get(key)
                seen[key] = st.status
                if old == st.status or not armed[0]:
                    continue
                if aborted_only and st.status == GoalStatus.STATUS_ABORTED:
                    events.append((time.monotonic(), 'controller gave up (follow_path aborted)'))
                elif not aborted_only and st.status in ACTIVE and old is None:
                    events.append((time.monotonic(), 'behaviour "%s" running' % name))
        node.create_subscription(GoalStatusArray, '/%s/_action/status' % name, callback, 10)

    armed = [False]      # ignore goals that were already there before this attempt

    watch('follow_path', True)
    for name in BEHAVIOURS:
        watch(name, False)

    start = None
    end = time.monotonic() + 10.0
    while start is None and time.monotonic() < end:
        spin_for(executor, 0.2)
        start = poses.get()
    if start is None or not client.wait_for_server(timeout_sec=10.0):
        line(FAIL, 'no robot pose or no Nav2: start SLAM + Nav2 first')
        return 1
    if not confirm('Goal %.1f m straight ahead. Block the robot once it moves. Ready?'
                   % args.distance, args.yes):
        return 1

    target = checks.relative_goal(start, args.distance, 0.0, 0.0)
    sent = client.send_goal_async(goal_msg(args.frame, target, node.get_clock().now().to_msg()))
    if not wait(executor, sent, 10.0) or not sent.result().accepted:
        line(FAIL, 'goal not accepted')
        return 1
    handle = sent.result()
    result = handle.get_result_async()
    spin_for(executor, 0.5)      # take in the goals that already exist
    events.clear()
    armed[0] = True
    tracker = checks.StallTracker(radius=args.radius)
    moved = False
    t0 = time.monotonic()
    last_print = 0.0
    print('Goal sent. Block the robot now.', flush=True)
    try:
        while time.monotonic() - t0 < args.timeout:
            executor.spin_once(timeout_sec=0.1)
            pose = poses.get()
            now = time.monotonic()
            if pose is not None:
                before = tracker.anchor
                tracker.update(now, pose[0], pose[1])
                if before is not None and tracker.anchor != before:
                    moved = True
            if events and moved:
                break
            if result.done():
                print('Nav2 finished the goal before any recovery (robot not blocked?)')
                break
            if moved and now - last_print >= 5.0:
                last_print = now
                print('  %.0f s since the robot last moved %.0f cm' % (
                    now - tracker.anchor_time, args.radius * 100), flush=True)
    except KeyboardInterrupt:
        print('\nInterrupted.')
    if not result.done():
        handle.cancel_goal_async()
        spin_for(executor, 1.0)

    first = events[0] if events and moved else None
    status, delay, note = checks.judge_recovery(
        tracker.anchor_time if moved else None, first[0] if first else None,
        args.limit, args.grace)
    print()
    line(status, 'T7: %s%s' % (
        'recovery after %.1f s (%s)' % (delay, first[1]) if delay is not None else 'no recovery',
        ' - ' + note if note else ''))
    path = save(args.results, 'recovery_test',
                {'verdict': status, 'delay_s': delay, 'event': first[1] if first else None,
                 'limit_s': args.limit, 'note': note})
    print('saved', path, '\nRun 4 attempts: RQ4.5.1 needs at least 3 passes.')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if status == PASS else 1


if __name__ == '__main__':
    sys.exit(main())
