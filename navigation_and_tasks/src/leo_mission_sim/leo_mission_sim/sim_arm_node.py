"""ROS 2 node: fake manipulator for the Gazebo mission (/manipulate_object).

SIMULATION ONLY (rules in arm_logic.py). Serves the same action the scheduler uses with the
real arm, so the mission runs end to end:

  act  /manipulate_object   leo_task_interfaces/action/ManipulateObject
  tf   map -> base_footprint   robot pose (map = Gazebo world: the robot spawns at the origin)
  sub  /system/shutdown     std_msgs/Empty: log the final result (RQ5.2)
  gz   /world/<world>/set_pose   moves the block (out of sight when picked, into the bin)

Pick and place take `action_time_sec` (like a real arm motion). The block is not shown on
the robot while carried.
"""
import math
import subprocess
import threading
import time

import rclpy
from leo_task_interfaces.action import ManipulateObject
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from .arm_logic import ArmWorld
from .world_gen import load_layout


def yaw_of(q):
    """Heading (rad) of a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SimArm(Node):
    """ROS 2 node 'sim_arm'."""

    def __init__(self):
        """Load the layout, create the action server, TF listener and shutdown subscription."""
        super().__init__('sim_arm')
        p = self.declare_parameter
        self.layout = load_layout(p('layout', '').value)
        self.world_name = self.layout['world_name']
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.action_time = float(p('action_time_sec', 3.0).value)
        self.world = ArmWorld.from_layout(
            self.layout, arm_base_x=float(p('arm_base_x_m', 0.15).value),
            reach=float(p('max_reach_m', 0.25).value),
            tolerance=float(p('reach_tolerance_m', 0.08).value))
        self.lock = threading.Lock()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        group = ReentrantCallbackGroup()
        self.server = ActionServer(self, ManipulateObject,
                                   p('action_name', '/manipulate_object').value,
                                   self.execute, callback_group=group)
        self.create_subscription(Empty, '/system/shutdown', self.on_shutdown, 1,
                                 callback_group=group)
        self.t0 = time.monotonic()
        self.get_logger().info('SIM arm ready (fake /manipulate_object, world %s)'
                               % self.world_name)

    def robot(self):
        """Robot pose (x, y, yaw) in the map frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time())
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def set_pose(self, name, x, y, z):
        """Move a model in Gazebo (UserCommands set_pose service)."""
        req = 'name: "%s", position: {x: %.3f, y: %.3f, z: %.3f}' % (name, x, y, z)
        cmd = ['gz', 'service', '-s', '/world/%s/set_pose' % self.world_name,
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000', '--req', req]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error('gz set_pose %s failed: %s' % (name, exc))
            return False
        if 'true' not in out.stdout:
            self.get_logger().error('gz set_pose %s failed: %s %s'
                                    % (name, out.stdout.strip(), out.stderr.strip()))
            return False
        return True

    def execute(self, goal_handle):
        """Pick or place, after `action_time_sec`, using the robot's pose at that moment."""
        goal = goal_handle.request
        feedback = ManipulateObject.Feedback()
        feedback.stage = goal.operation + ': moving the arm'
        goal_handle.publish_feedback(feedback)
        time.sleep(self.action_time)
        result = ManipulateObject.Result()
        robot = self.robot()
        if robot is None:
            result.success, result.holding_known = False, False
            result.message = 'no robot pose (TF %s -> %s)' % (self.frame, self.base_frame)
            goal_handle.abort()
            return result
        with self.lock:
            if goal.operation == 'pick':
                ok, holding, msg, obj = self.world.pick(robot)
                if ok:
                    k = sorted(self.world.blocks).index(obj.name)
                    self.set_pose(obj.name, 50.0 + k, 50.0, 0.1)    # out of sight
            elif goal.operation == 'place':
                ok, holding, msg, pair = self.world.place(robot)
                if ok:
                    block, bin_ = pair
                    b = self.layout['bin']
                    self.set_pose(block.name, bin_.x, bin_.y,
                                  b['wall'] + self.layout['block_size'] / 2 + 0.05)
            else:
                ok, holding, msg = False, bool(self.world.carried), \
                    'unknown operation ' + repr(goal.operation)
        result.success, result.holding_known, result.holding_object = ok, True, holding
        result.message = msg
        log = self.get_logger().info if ok else self.get_logger().warning
        log('SIM arm %s (target %s): %s' % (goal.operation, goal.target.object_id, msg))
        if ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def on_shutdown(self, _msg):
        """Mission finished: log what is in which bin."""
        with self.lock:
            done = self.world.delivered
            lines = ['%s -> %s' % (b, done[b]) for b in sorted(done)]
        self.get_logger().info('SIM: shutdown received after %.0f s; delivered %d of %d: %s'
                               % (time.monotonic() - self.t0, len(lines),
                                  len(self.world.blocks), ', '.join(lines) or 'none'))


def main(args=None):
    """Entry point (multi-threaded: the action waits while TF keeps arriving)."""
    rclpy.init(args=args)
    node = SimArm()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
