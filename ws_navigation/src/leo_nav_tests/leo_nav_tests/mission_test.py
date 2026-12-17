"""T12 / T13 full mission: record and judge a whole run of the task scheduler.

    ros2 run leo_nav_tests mission_test                          # T12: presses start
    ros2 run leo_nav_tests mission_test --expect search_exhausted  # T13: two blocks only
    ros2 run leo_nav_tests mission_test --no-start               # start pressed elsewhere

Needs the whole mission running (navigation.launch.py, mission.launch.py, perception and the
arm server). Calls /task_scheduler/start (unless --no-start), records every state change of
/task_scheduler/status, the robot pose at each PICKING / PLACING (for comparison with the
tape-measure distances of T10 / T11) and Nav2 goals, until the scheduler is COMPLETED,
ERROR or STOPPED; then watches 10 s more for Nav2 goals that should no longer come.

Checks: final state COMPLETED with the expected outcome; blocks delivered; a full
block -> bin sequence for each delivered block; three bins recorded in the map (RQ4.3.1);
mission time within the limit (C2, 20 min); SHUTTING_DOWN after the last block (RQ4.4);
no Nav2 goal after the end (RQ4.4.2); for T13 the return to the start (RQ4.4.1).
Short states (PICKING, PLACING, SHUTTING_DOWN) can be skipped in the 10 Hz status, so the
trips are counted from the driving states and the shutdown from /system/shutdown.
Contacts are not visible to the script: count them (--contacts) or note them afterwards.
Ctrl+C calls /task_scheduler/stop (a software stop, not an e-stop) and saves the record.
Writes ~/nav_test_results/mission_test_<time>.json/.csv.
"""
import argparse
import json
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from . import checks
from .checks import FAIL, PASS, MissionRecorder
from .common import PoseSource, confirm, line, save, spin_for, wait_until


def call(executor, client, timeout=10.0):
    """Call a Trigger service; returns the response or None."""
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(Trigger.Request())
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.1)
    return future.result() if future.done() else None


def main(argv=None):
    """Start (optionally) and record one mission."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--no-start', action='store_true')
    parser.add_argument('--expect', default='all_delivered',
                        choices=['all_delivered', 'search_exhausted'])
    parser.add_argument('--time-limit', type=float, default=1200.0)
    parser.add_argument('--timeout', type=float, default=1800.0)
    parser.add_argument('--after', type=float, default=10.0,
                        help='seconds to watch for Nav2 goals after the end')
    parser.add_argument('--layout', default='')
    parser.add_argument('--contacts', type=int, default=None)
    parser.add_argument('--frame', default='map')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--yes', action='store_true')
    parser.add_argument('--wait', type=float, default=20.0,
                        help='seconds to wait for the status topic at the start')
    parser.add_argument('--results', default='~/nav_test_results')
    args = parser.parse_args(remove_ros_args(argv or sys.argv)[1:])

    rclpy.init(args=argv)
    node = Node('nav_test_mission')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    poses = PoseSource(node, args.frame, args.base_frame)
    rec = MissionRecorder()
    rows = []
    goals_seen = set()

    def on_status(msg):
        snap = json.loads(msg.data)
        before = rec.states[-1][1] if rec.states else None
        rec.status(time.monotonic(), snap)
        state = snap.get('state')
        if state != before:
            pose = poses.get()
            rows.append([snap.get('elapsed_sec'), before, state, snap.get('active_object'),
                         *(['%.3f' % v for v in pose] if pose else ['', '', '']),
                         len(snap.get('completed') or [])])
            print('  %6s s  %-22s block %s  delivered %d%s' % (
                snap.get('elapsed_sec'), state, snap.get('active_object'),
                len(snap.get('completed') or []),
                '  robot (%.2f, %.2f)' % pose[:2] if pose and state in ('PICKING', 'PLACING')
                else ''), flush=True)

    def on_nav(msg):
        for st in msg.status_list:
            key = bytes(st.goal_info.goal_id.uuid)
            if key not in goals_seen and st.status in (GoalStatus.STATUS_ACCEPTED,
                                                       GoalStatus.STATUS_EXECUTING):
                goals_seen.add(key)
                rec.nav_goal_started(time.monotonic())

    node.create_subscription(String, '/task_scheduler/status', on_status, 10)
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', on_nav, 10)

    def on_shutdown(_msg):
        rec.shutdown_requested = True
        print('  /system/shutdown received', flush=True)

    node.create_subscription(Empty, '/system/shutdown', on_shutdown, 10)
    start = node.create_client(Trigger, '/task_scheduler/start')
    stop = node.create_client(Trigger, '/task_scheduler/stop')

    # Discovery between nodes can take several seconds (seen in CI: 2 s was too short).
    if not wait_until(executor, lambda: bool(rec.states), args.wait):
        line(FAIL, 'no /task_scheduler/status: is mission.launch.py running?')
        return 1
    if not args.no_start:
        if rec.states[-1][1] != 'IDLE':
            line(FAIL, 'scheduler is %s, not IDLE: restart mission.launch.py' % rec.states[-1][1])
            return 1
        if not confirm('Start the mission? Arena ready, nobody touches the robot or keyboard.',
                       args.yes):
            return 1
        response = call(executor, start)
        if response is None or not response.success:
            line(FAIL, 'start refused: %s' % (response.message if response else 'no answer'))
            return 1
        print('Mission started.', flush=True)
    else:
        print('Waiting for the mission to be started ...', flush=True)

    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < args.timeout and not rec.finished:
            executor.spin_once(timeout_sec=0.1)
        if rec.finished:
            spin_for(executor, args.after)
    except KeyboardInterrupt:
        print('\nInterrupted: calling /task_scheduler/stop (software stop only).')
        call(executor, stop, 5.0)
        spin_for(executor, 1.0)

    results = rec.judge(args.expect, args.time_limit)
    if args.contacts is not None:
        results.append((PASS if args.contacts == 0 else FAIL, 'contacts: %d' % args.contacts))
    verdict = checks.overall(results)
    print()
    for status, note in results:
        line(status, note)
    line(verdict, '%s: mission %s' % ('T12' if args.expect == 'all_delivered' else 'T13',
                                      'passed' if verdict == PASS else
                                      'passed with warnings' if verdict == checks.WARN
                                      else 'FAILED'))
    path = save(args.results, 'mission_test',
                {'verdict': verdict, 'expect': args.expect, 'layout': args.layout,
                 'checks': [{'status': s, 'note': n} for s, n in results],
                 'timeline': rec.timeline(), 'final_status': rec.last},
                rows, ['elapsed_s', 'from', 'to', 'block', 'robot_x', 'robot_y', 'robot_yaw',
                       'delivered'])
    print('saved', path)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if verdict != FAIL else 1


if __name__ == '__main__':
    sys.exit(main())
