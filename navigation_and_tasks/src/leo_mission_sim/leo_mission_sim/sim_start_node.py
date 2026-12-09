"""ROS 2 node: press "start" once the simulated robot is ready (SIMULATION ONLY).

Stands in for the start button (RQ5.1, Elkiya's integration on the real robot). It waits
until Nav2's /navigate_to_pose, the arm's /manipulate_object and the scheduler's start
service exist, waits `settle_sec` more for the first map, then calls /task_scheduler/start
once and exits. Without it the scheduler would stop with a server timeout if the start
command came before Nav2 is active.
"""
import time

import rclpy
from leo_task_interfaces.action import ManipulateObject
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger


def main(args=None):
    """Wait for the servers, call start, print the answer and exit."""
    rclpy.init(args=args)
    node = Node('sim_start')
    settle = float(node.declare_parameter('settle_sec', 5.0).value)
    log = node.get_logger()
    nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    arm = ActionClient(node, ManipulateObject, '/manipulate_object')
    start = node.create_client(Trigger, '/task_scheduler/start')
    try:
        for name, ready in (('Nav2 /navigate_to_pose', nav.wait_for_server),
                            ('arm /manipulate_object', arm.wait_for_server),
                            ('/task_scheduler/start', start.wait_for_service)):
            log.info('Waiting for %s ...' % name)
            while rclpy.ok() and not ready(timeout_sec=2.0):
                pass
        log.info('All servers ready; starting the mission in %.0f s' % settle)
        time.sleep(settle)
        future = start.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        reply = future.result()
        if reply is None:
            log.error('No answer from /task_scheduler/start')
        else:
            log.info('Start: success=%s, state %s' % (reply.success, reply.message))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
