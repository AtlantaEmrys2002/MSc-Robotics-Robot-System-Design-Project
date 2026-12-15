"""End-to-end check on ROS 2 Jazzy: run after `ros2 launch leo_task_scheduler
mock_mission.launch.py` is up. Starts the mission and waits for the scheduler to finish.

Passes when the scheduler reaches COMPLETED with outcome all_delivered and explore_lite
(not the legacy explorer) drove the search. Used by .github/workflows/ros-jazzy.yml
(team repository: navigation-ros-jazzy.yml at its root);
can also be run by hand on the lab PC:
    python3 ci/e2e_mock_mission.py --timeout 900
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    """Call /task_scheduler/start on a running mock mission and wait for the result.

    Returns 0 (PASS) if the scheduler reaches COMPLETED with the expected outcome
    (default all_delivered) and, unless --no-explore-lite, explore_lite reported its status.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=900.0)
    parser.add_argument('--expect', default='all_delivered')
    parser.add_argument('--no-explore-lite', action='store_true',
                        help='do not require explore_lite status messages (legacy)')
    args = parser.parse_args()

    rclpy.init()
    node = Node('e2e_mock_mission')
    last = {}
    lite = []
    node.create_subscription(String, '/task_scheduler/status',
                             lambda m: last.update(json.loads(m.data)), 10)
    if not args.no_explore_lite:
        from explore_lite_msgs.msg import ExploreStatus
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(ExploreStatus, '/explore/status',
                                 lambda m: lite.append(m.status), qos)
    start = node.create_client(Trigger, '/task_scheduler/start')
    deadline = time.monotonic() + 120.0
    while not start.wait_for_service(timeout_sec=1.0):
        if time.monotonic() > deadline:
            print('FAIL: /task_scheduler/start not available')
            return 1
    future = start.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    print('start ->', future.result())

    t0 = time.monotonic()
    printed = None
    while time.monotonic() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.5)
        state = last.get('state')
        if state != printed:
            printed = state
            print('%6.1f s  %s  completed=%s' % (time.monotonic() - t0, state,
                                                 last.get('completed')), flush=True)
        if state in ('COMPLETED', 'ERROR', 'STOPPED'):
            break
    print('final status:', json.dumps(last, indent=1))
    print('explore_lite status messages:', lite)
    ok = last.get('state') == 'COMPLETED' and last.get('outcome') == args.expect
    if not args.no_explore_lite and not lite:
        print('FAIL: no explore_lite status received (was explore_lite running?)')
        ok = False
    print('PASS' if ok else 'FAIL')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
