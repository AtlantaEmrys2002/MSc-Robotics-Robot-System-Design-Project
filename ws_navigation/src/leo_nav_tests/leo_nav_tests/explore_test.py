"""T8 / T9 exploration run: time, coverage and distance until the search is done.

    ros2 run leo_nav_tests explore_test                 # starts exploration and records
    ros2 run leo_nav_tests explore_test --no-start      # someone else starts it

Needs exploration_test.launch.py (SLAM + Nav2 + explore_coverage + explore_lite) running and
no task scheduler. Requests exploration on /explore/resume (unless --no-start), then
records /explore_coverage/status (camera coverage, search pass, explore_lite state) and the
robot path from TF until explore_coverage reports the search done ("Search exhausted").

Pass: the search finishes within --time-limit (default 1200 s = the whole 20-minute mission,
C2; the exploration has to leave time for picking and placing, so report the time to the
team). Contacts and manual interventions are not visible to the script: count them and
enter them with --contacts / --interventions, or note them afterwards.
Ctrl+C pauses exploration and saves what was recorded.
Writes ~/nav_test_results/explore_test_<time>.json/.csv (one row per second).
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, String

from .checks import FAIL, PASS, ExplorationRecorder
from .common import PoseSource, confirm, line, save, spin_for, wait_until


def main(argv=None):
    """Request exploration and record until it is done."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--no-start', action='store_true',
                        help='do not publish /explore/resume true')
    parser.add_argument('--time-limit', type=float, default=1200.0)
    parser.add_argument('--timeout', type=float, default=1500.0,
                        help='stop recording after this many seconds')
    parser.add_argument('--layout', default='', help='free text, e.g. "half arena, 2 boxes"')
    parser.add_argument('--contacts', type=int, default=None)
    parser.add_argument('--interventions', type=int, default=None)
    parser.add_argument('--frame', default='map')
    parser.add_argument('--base-frame', default='base_footprint')
    parser.add_argument('--yes', action='store_true')
    parser.add_argument('--wait', type=float, default=20.0,
                        help='seconds to wait for the status topic at the start')
    parser.add_argument('--results', default='~/nav_test_results')
    args = parser.parse_args(remove_ros_args(argv or sys.argv)[1:])

    rclpy.init(args=argv)
    node = Node('nav_test_explore')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    poses = PoseSource(node, args.frame, args.base_frame)
    rec = ExplorationRecorder()
    last = {}

    def on_status(msg):
        snap = json.loads(msg.data)
        last.clear()
        last.update(snap)
        rec.status(time.monotonic(), snap)

    node.create_subscription(String, '/explore_coverage/status', on_status, 10)
    resume = node.create_publisher(Bool, '/explore/resume', 10)

    # Discovery between nodes can take several seconds (seen in CI: 2 s was too short).
    if not wait_until(executor, lambda: bool(last), args.wait):
        line(FAIL, 'no /explore_coverage/status: is exploration_test.launch.py running?')
        return 1
    if not args.no_start:
        if not confirm('The robot will explore on its own. Arena ready and someone at the robot?',
                       args.yes):
            return 1
        resume.publish(Bool(data=True))
        print('Exploration requested.', flush=True)
    else:
        print('Waiting for someone to request exploration ...', flush=True)

    rows = []
    t0 = time.monotonic()
    next_row = t0
    try:
        while time.monotonic() - t0 < args.timeout:
            executor.spin_once(timeout_sec=0.1)
            now = time.monotonic()
            pose = poses.get()
            if pose is not None and rec.start_time is not None:
                rec.pose(pose[0], pose[1])
            if now >= next_row:
                next_row += 1.0
                d = rec.duration(now)
                rows.append(['' if d is None else '%.0f' % d,
                             *(['%.2f' % v for v in pose[:2]] if pose else ['', '']),
                             last.get('covered_fraction', ''), last.get('search_pass', ''),
                             last.get('explore_lite', ''), '%.1f' % rec.path_length])
                if d is not None and int(d) % 15 == 0:
                    print('  %4.0f s  coverage %s  pass %s  explore_lite %s  driven %.1f m' % (
                        d, last.get('covered_fraction'), last.get('search_pass'),
                        last.get('explore_lite'), rec.path_length), flush=True)
            if rec.done_time is not None:
                break
    except KeyboardInterrupt:
        print('\nInterrupted.')
    if rec.done_time is None and not args.no_start:
        resume.publish(Bool(data=False))
        spin_for(executor, 0.5)
        print('Exploration paused.')

    now = time.monotonic()
    status, note = rec.judge(now, args.time_limit)
    duration = rec.duration(now)
    print()
    line(status, 'T8/T9: %s%s' % (
        'search done after %.0f s' % duration if rec.done_time is not None else
        'search not done' + (' after %.0f s' % duration if duration else ''),
        ' - ' + note if note else ''))
    print('  max camera coverage %.0f %%, search passes %d, driven %.1f m' % (
        rec.max_coverage * 100, rec.passes, rec.path_length))
    print('  explore_lite states: %s' % ' -> '.join(rec.lite_states))
    path = save(args.results, 'explore_test',
                {'verdict': status, 'note': note, 'layout': args.layout,
                 'duration_s': duration, 'max_coverage': rec.max_coverage,
                 'search_passes': rec.passes, 'driven_m': round(rec.path_length, 2),
                 'explore_lite_states': rec.lite_states, 'contacts': args.contacts,
                 'interventions': args.interventions, 'time_limit_s': args.time_limit},
                rows, ['t_s', 'x', 'y', 'covered_fraction', 'search_pass', 'explore_lite',
                       'driven_m'])
    print('saved', path)
    print('Also note contacts and interventions (not visible to the script).')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if status == PASS else 1


if __name__ == '__main__':
    sys.exit(main())
