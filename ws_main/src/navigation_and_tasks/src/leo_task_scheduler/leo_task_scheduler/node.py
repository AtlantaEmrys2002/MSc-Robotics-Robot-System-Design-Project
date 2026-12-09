"""ROS 2 adapter. All callbacks run on the default single-threaded executor."""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from leo_task_interfaces.action import ManipulateObject
from leo_task_interfaces.srv import RegisterBin, SubmitTarget
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from leo_task_interfaces.msg import Target as TargetMsg

from .core import HALTED, Bin, Pose, Scheduler, Target
from .geometry import apply_transform

NOT_SET = [float('nan')] * 5
INSTANT = ('explore', 'pause_explore', 'shutdown')
# States in which the robot turns on the spot and dwells at each heading so that perception
# can confirm a bin (several frames) before it turns further.
LOOKING = ('SURVEYING_BINS', 'WAITING_FOR_BIN')


class SchedulerNode(Node):
    """ROS 2 node 'task_scheduler' that runs the mission state machine (core.Scheduler).

    Provides the services ~/start, ~/stop, ~/finish_input, ~/submit_target and
    ~/register_bin; publishes the mission state as JSON on ~/status; sends goals to the
    Nav2 NavigateToPose action and the ManipulateObject arm action; pauses and resumes
    exploration on /explore/resume; publishes /system/shutdown when the mission is done
    (RQ5.2). All callbacks run on the default single-threaded executor.
    """
    def __init__(self):
        """Declare all parameters, create the core scheduler, ROS interfaces and the 10 Hz timer.

        Key parameters: mission_time_limit_sec (C2, default 1200 s), max_pick_retries (RQ2.4.1),
        when_search_exhausted (RQ4.4.1), manipulator_input_frame (RQ2.1.2, default base_link),
        shutdown_on_complete (RQ5.2).
        @throws ValueError for an invalid frame, home pose, bin pose or non-positive timeout.
        """
        super().__init__('task_scheduler')
        self.frame = self.declare_parameter('global_frame', 'map').value
        # Colours are not known before the mission: leave unset to accept any colour name
        # perception reports. Set it only to restrict the accepted names.
        colors = self.declare_parameter('colors', Parameter.Type.STRING_ARRAY).value or []
        bins = {}
        for color in colors:
            # Optional, for testing only: [centre_x, centre_y, approach_x, approach_y,
            # approach_yaw]. In the mission, bins are registered by perception (RQ4.3.1).
            values = self.declare_parameter('bin_poses.' + color, NOT_SET).value
            if all(math.isnan(v) for v in values):
                continue
            if len(values) != 5:
                raise ValueError('bin_poses entries must be [cx, cy, ax, ay, ayaw]')
            bins[color] = Bin(color, Pose(values[0], values[1], 0.0), Pose(*values[2:]))
        home = self.declare_parameter('home_pose', [0.0, 0.0, 0.0]).value
        if len(home) != 3:
            raise ValueError('home_pose must be [x, y, yaw]')
        self.core = Scheduler(
            colors, bins, Pose(*home),
            expected_targets=self.declare_parameter('expected_targets', 3).value,
            max_nav_retries=self.declare_parameter('max_nav_retries', 1).value,
            explore=self.declare_parameter('exploration_enabled', True).value,
            # RQ4.4.2: stop navigating after the last block (it is placed at the bins,
            # next to the start). true: drive back to the start pose first.
            return_home=self.declare_parameter('return_home_when_done', False).value,
            # RQ4.4.1: nothing left to explore and fewer than 3 blocks: 'return_home'
            # (default), 'stop' (where it is) or 'keep_searching' (until the time limit).
            on_exhausted=self.declare_parameter('when_search_exhausted', 'return_home').value,
            # RQ2.4.1: further grasp attempts before giving a block up.
            max_pick_retries=self.declare_parameter('max_pick_retries', 3).value,
            # Look round at the start for the bins (next to the start, A6 / C4) before
            # searching, so their colours and positions are known first (RQ4.3.1).
            survey_bins=self.declare_parameter('survey_bins_at_start', True).value,
            expected_bins=self.declare_parameter('expected_bins', 3).value,
            bin_recheck_move_m=self.declare_parameter('bin_recheck_move_m', 0.04).value,
            max_bin_reapproaches=self.declare_parameter('max_bin_reapproaches', 1).value)
        # RQ2.1.2: block and bin positions are given to the manipulator in the robot
        # frame F_R. Empty string: send them in the global frame instead.
        self.manip_frame = self.declare_parameter('manipulator_input_frame', 'base_link').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last_state = None
        # C2: 20 minutes from the start command. 0 disables the limit.
        self.time_limit = float(self.declare_parameter('mission_time_limit_sec', 1200.0).value)
        self.started_at = None
        self.server_timeout = self.declare_parameter('server_timeout_sec', 10.0).value
        self.action_timeout = self.declare_parameter('action_timeout_sec', 120.0).value
        self.max_age = self.declare_parameter('target_max_age_sec', 30.0).value
        self.bin_wait = self.declare_parameter('bin_wait_timeout_sec', 60.0).value
        self.shutdown_enabled = self.declare_parameter('shutdown_on_complete', False).value
        # After asking the explorer to pause, wait before sending our own Nav2 goal so that
        # a goal the explorer sent just before the pause cannot replace ours.
        self.pause_settle = self.declare_parameter('explore_pause_settle_sec', 1.0).value
        # Looking around for an unseen bin: stay at each 45 degree step long enough for
        # perception to confirm the bin (several frames) before turning further.
        self.look_dwell = self.declare_parameter('look_dwell_sec', 2.0).value
        # Wait this long at the bin for the newest camera position before placing.
        self.bin_check = self.declare_parameter('bin_check_sec', 1.5).value
        if not self.frame or not all(
                math.isfinite(x) and x > 0 for x in (
                    self.server_timeout, self.action_timeout, self.max_age, self.bin_wait)):
            raise ValueError('Frame and finite positive timeouts are required')
        self.nav = ActionClient(self, NavigateToPose, self.declare_parameter(
            'navigation_action', '/navigate_to_pose').value)
        self.arm = ActionClient(self, ManipulateObject, self.declare_parameter(
            'manipulation_action', '/manipulate_object').value)
        self.explore_pub = self.create_publisher(Bool, self.declare_parameter(
            'explore_resume_topic', '/explore/resume').value, 10)
        self.shutdown_pub = self.create_publisher(Empty, self.declare_parameter(
            'shutdown_topic', '/system/shutdown').value, 1)
        self.status = self.create_publisher(String, '~/status', 10)
        self.create_service(SubmitTarget, '~/submit_target', self.submit)
        self.create_service(RegisterBin, '~/register_bin', self.register_bin)
        self.create_service(Trigger, '~/start', self.start)
        self.create_service(Trigger, '~/finish_input', self.finish_input)
        self.create_service(Trigger, '~/stop', self.stop)
        self.targets = {}
        self.command = None
        self.goal_handle = None
        self.sending = False
        self.cancel_requested = False
        self.explore_paused_on_halt = False
        self.deadline = 0.0
        self.bin_wait_since = None
        self.settle_until = 0.0
        self.look_until = 0.0
        self.timer = self.create_timer(
            0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Ready in IDLE; call ~/start to begin the search')

    # ----- input validation ------------------------------------------------------------

    def check_stamp(self, message):
        """Check that a PoseStamped is in the global frame and recent.

        @throws ValueError if the frame is wrong or the stamp is missing, older than
        target_max_age_sec or more than 1 s in the future.
        """
        stamp = message.header.stamp
        seconds = stamp.sec + stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if message.header.frame_id != self.frame:
            raise ValueError('Pose frame must be ' + self.frame + '; transform upstream')
        if seconds <= 0 or not -1.0 <= now - seconds <= self.max_age:
            raise ValueError('Pose timestamp missing, stale, or in the future')

    def read_pose(self, message):
        """Convert a planar PoseStamped (map frame) into a core Pose.

        @throws ValueError for stale/foreign-frame stamps, non-finite values, a non-normalised
        quaternion or a non-planar pose (z, roll or pitch not zero).
        """
        self.check_stamp(message)
        p, q = message.pose.position, message.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            raise ValueError('Pose contains non-finite values')
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if abs(norm - 1.0) > 0.01:
            raise ValueError('Pose needs a normalized quaternion')
        if abs(p.z) > 0.001 or abs(q.x) > 0.001 or abs(q.y) > 0.001:
            raise ValueError('This scheduler accepts planar poses only')
        return Pose(p.x, p.y, 2.0 * math.atan2(q.z, q.w))

    # ----- services --------------------------------------------------------------------

    def submit(self, request, response):
        """Service ~/submit_target: queue a block reported by the perception bridge."""
        try:
            t = request.target
            target = Target(t.object_id, t.color,
                            self.read_pose(t.object_pose), self.read_pose(t.approach_pose))
            self.core.submit(target)
            self.targets[t.object_id] = t
            response.accepted, response.message = True, 'Queued ' + t.object_id
        except ValueError as exc:
            response.accepted, response.message = False, str(exc)
        return response

    def register_bin(self, request, response):
        """Service ~/register_bin: store or refresh a bin position (RQ4.3.1)."""
        try:
            item = Bin(request.color, self.read_pose(request.bin_pose),
                       self.read_pose(request.approach_pose))
            self.core.register_bin(item)
            response.accepted, response.message = True, 'Registered ' + request.color + ' bin'
        except ValueError as exc:
            response.accepted, response.message = False, str(exc)
        return response

    def trigger(self, method, response):
        """Run a core method for a Trigger service and fill the response.

        On success the response message is the new mission state; a ValueError becomes a
        failed response with the error text.
        """
        try:
            method()
            response.success, response.message = True, self.core.state
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def start(self, request, response):
        """Service ~/start: begin the mission and start the 20-minute clock (C2)."""
        response = self.trigger(self.core.start, response)
        if response.success:
            self.started_at = time.monotonic()
            if self.core.state == 'SURVEYING_BINS':
                self.look_until = time.monotonic() + self.look_dwell  # first: straight ahead
        return response

    def elapsed(self):
        """Seconds since ~/start (monotonic clock), or None before the start."""
        return None if self.started_at is None else time.monotonic() - self.started_at

    def finish_input(self, request, response):
        """Explorer (or a tester) reports that no reachable unexplored area is left."""
        return self.trigger(self.core.close_input, response)

    def stop(self, request, response):
        """Service ~/stop: latch STOPPED, cancel the active goal and pause exploration."""
        self.core.stop()
        self.cancel()
        self.pause_exploration_after_halt()
        response.success = True
        response.message = 'Stop latched; cancellation requested, not confirmed'
        return response

    # ----- helpers ---------------------------------------------------------------------

    def cancel(self):
        """Request cancellation of the active Nav2 or arm goal (at most once per goal)."""
        if self.goal_handle is not None and not self.cancel_requested:
            self.cancel_requested = True
            self.goal_handle.cancel_goal_async().add_done_callback(self.cancel_response)

    def cancel_response(self, future):
        """Log an error if the action server refused or failed the cancellation."""
        try:
            if not future.result().goals_canceling:
                self.get_logger().error('Action did not accept cancellation; check robot')
        except Exception as exc:
            self.get_logger().error('Cancellation failed: ' + str(exc))

    def pause_exploration_after_halt(self):
        """Publish one pause request to the explorer after the mission halts."""
        if not self.explore_paused_on_halt:
            self.explore_paused_on_halt = True
            self.explore_pub.publish(Bool(data=False))

    def to_manip_frame(self, message):
        """PoseStamped in the global frame -> robot frame F_R (RQ2.1.2), using latest TF."""
        if not self.manip_frame or not message.header.frame_id:
            return message
        t = self.tf_buffer.lookup_transform(
            self.manip_frame, message.header.frame_id, Time()).transform
        p, q = message.pose.position, message.pose.orientation
        out = PoseStamped()
        out.header.frame_id = self.manip_frame
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x, out.pose.position.y, out.pose.position.z = \
            apply_transform(t, p.x, p.y, p.z)
        r = t.rotation  # orientation: r * q
        out.pose.orientation.w = r.w * q.w - r.x * q.x - r.y * q.y - r.z * q.z
        out.pose.orientation.x = r.w * q.x + r.x * q.w + r.y * q.z - r.z * q.y
        out.pose.orientation.y = r.w * q.y - r.x * q.z + r.y * q.w + r.z * q.x
        out.pose.orientation.z = r.w * q.z + r.x * q.y - r.y * q.x + r.z * q.w
        return out

    def target_for_arm(self, t):
        """Copy of the reported target with its object pose in the robot frame."""
        return TargetMsg(object_id=t.object_id, color=t.color, shape=t.shape,
                         object_pose=self.to_manip_frame(t.object_pose),
                         approach_pose=t.approach_pose)

    def pose_message(self, pose):
        """Build a PoseStamped in the global frame from a core Pose.

        @param pose  Pose, or None for an empty message (frame_id "" means "not known").
        """
        result = PoseStamped()
        if pose is None:
            return result  # empty: frame_id "" marks "not known"
        result.header.frame_id = self.frame
        result.header.stamp = self.get_clock().now().to_msg()
        result.pose.position.x = float(pose.x)
        result.pose.position.y = float(pose.y)
        result.pose.orientation.z = math.sin(pose.yaw / 2)
        result.pose.orientation.w = math.cos(pose.yaw / 2)
        return result

    def run_instant(self, cmd):
        """explore / pause_explore / shutdown complete as soon as they are published."""
        if cmd.operation == 'shutdown':
            if self.shutdown_enabled:
                self.get_logger().warning('All blocks delivered; shutting the robot down')
                self.shutdown_pub.publish(Empty())
            else:
                self.get_logger().info(
                    'All blocks delivered and robot at start; shutdown_on_complete is false, '
                    'so the robot is only stopped')
        else:
            self.explore_pub.publish(Bool(data=cmd.operation == 'explore'))
            if cmd.operation == 'pause_explore':
                self.settle_until = time.monotonic() + self.pause_settle
                return  # finished in dispatch() once the settle time has passed
        self.core.finish(cmd.token, True)
        self.command = None

    # ----- main loop -------------------------------------------------------------------

    def tick(self):
        """Timer callback (10 Hz): advance the mission and publish ~/status.

        Any unexpected exception latches the mission in ERROR. Every state change is logged
        as 'State: A -> B' (RQ5.4, RQ8.1).
        """
        try:
            self.dispatch()
        except Exception as exc:
            self.core.fail('Adapter error: ' + str(exc))
            self.cancel()
            self.pause_exploration_after_halt()
            self.get_logger().error(str(exc))
        if self.core.state != self.last_state:
            # RQ5.4 / RQ8.1: the current mission state is always visible in the log.
            self.get_logger().info('State: %s -> %s' % (self.last_state, self.core.state))
            self.last_state = self.core.state
        status = self.core.snapshot()
        elapsed = self.elapsed()
        status['elapsed_sec'] = None if elapsed is None else round(elapsed, 1)
        status['time_limit_sec'] = self.time_limit
        self.status.publish(String(data=json.dumps(status)))

    def dispatch(self):
        """Execute the scheduler's next command.

        Applies the mission time limit, the bin-wait timeout and the explorer pause settle
        time; drops blocks whose detection went stale; and sends Nav2 or ManipulateObject goals
        with server and action deadlines. Block and bin positions are converted to the
        manipulator input frame before they are sent to the arm (RQ2.1.2).
        """
        elapsed = self.elapsed()
        if self.time_limit > 0 and elapsed is not None and elapsed >= self.time_limit \
                and self.core.time_up():
            self.get_logger().warning('Time limit (%.0f s) reached: stopping. Delivered: %s'
                                      % (self.time_limit, self.core.completed))
            self.command = None
        if self.core.state in HALTED:
            self.cancel()
            self.pause_exploration_after_halt()
            return
        if self.core.state == 'WAITING_FOR_BIN':
            if self.bin_wait_since is None:
                self.bin_wait_since = time.monotonic()
            elif time.monotonic() - self.bin_wait_since > self.bin_wait:
                self.core.bin_wait_timed_out()
                return
        else:
            self.bin_wait_since = None
        if self.command is not None and self.command.operation == 'pause_explore':
            if time.monotonic() >= self.settle_until:
                self.core.finish(self.command.token, True)
                self.command = None
            return
        if self.command is None:
            if self.core.state in LOOKING and time.monotonic() < self.look_until:
                return  # still looking in this direction
            if self.core.state == 'CHECKING_BIN' and time.monotonic() < self.look_until:
                return  # waiting for the newest bin position from the camera
            self.command = self.core.next_command()
            if self.command is None:
                return
            if self.core.state in LOOKING and self.command.operation == 'navigate':
                what = ('the %s bin' % self.command.target.color
                        if self.command.target is not None else
                        'the bins (%d of %d known)' % (len(self.core.bins),
                                                       self.core.expected_bins))
                self.get_logger().info('Looking for %s: turning to %.0f deg'
                                       % (what, math.degrees(self.command.pose.yaw)))
            if self.command.operation in INSTANT:
                self.run_instant(self.command)
                return
            if self.core.state == 'NAVIGATING_TO_OBJECT':
                # Do not drive toward a detection that expired while queued. This is not a
                # failure: forget the block so that perception can report it again.
                t = self.targets[self.command.target.object_id]
                try:
                    self.check_stamp(t.object_pose)
                    self.check_stamp(t.approach_pose)
                except ValueError as exc:
                    self.core.drop_active_target(str(exc))
                    self.targets.pop(t.object_id, None)
                    self.command = None
                    self.get_logger().warning(
                        'Dropped %s (%s); waiting for it to be reported again'
                        % (t.object_id, exc))
                    return
            self.deadline = time.monotonic() + self.server_timeout
            self.cancel_requested = False
        if time.monotonic() > self.deadline:
            self.core.fail('Server/goal timeout; verify action termination before restart')
            self.cancel()
            return
        if self.sending or self.goal_handle is not None:
            return
        cmd = self.command
        client = self.nav if cmd.operation == 'navigate' else self.arm
        if not client.server_is_ready():
            return
        if cmd.operation == 'navigate':
            goal = NavigateToPose.Goal()
            goal.pose = self.pose_message(cmd.pose)
        else:
            bin_item = self.core.bins.get(cmd.target.color)
            goal = ManipulateObject.Goal()
            goal.operation = cmd.operation
            try:
                goal.target = self.target_for_arm(self.targets[cmd.target.object_id])
                goal.bin_pose = self.to_manip_frame(
                    self.pose_message(bin_item and bin_item.bin_pose))
            except TransformException as exc:
                self.get_logger().warning('Waiting for TF to %s: %s'
                                          % (self.manip_frame, exc),
                                          throttle_duration_sec=2.0)
                return  # retried next tick; the server/goal deadline still applies
            goal.bin_approach_pose = self.pose_message(bin_item and bin_item.approach_pose)
        self.sending = True
        self.deadline = time.monotonic() + self.action_timeout
        client.send_goal_async(goal).add_done_callback(
            lambda future: self.goal_response(future, cmd))

    def goal_response(self, future, command):
        """Handle goal acceptance; cancels a goal that was accepted after a stop or timeout."""
        self.sending = False
        try:
            handle = future.result()
            if not handle.accepted:
                self.core.finish(command.token, False, message='Action rejected goal')
                self.clear(command)
                return
            # A stop/timeout may have happened while goal acceptance was pending.
            if self.core.pending is None or self.core.pending.token != command.token:
                handle.cancel_goal_async().add_done_callback(self.cancel_response)
                self.get_logger().warning('Late accepted goal: cancellation requested')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(
                lambda done: self.action_result(done, command))
        except Exception as exc:
            self.core.fail('Goal request failed: ' + str(exc))
            self.clear(command)

    def action_result(self, future, command):
        """Pass a Nav2 or arm action result to the core scheduler.

        For pick/place the payload state is taken from holding_object only when
        holding_known is true; otherwise it is reported as unknown.
        """
        try:
            wrapped = future.result()
            success = wrapped.status == GoalStatus.STATUS_SUCCEEDED
            holding, detail = None, ''
            if command.operation != 'navigate':
                result = wrapped.result
                success = success and result.success
                holding = result.holding_object if result.holding_known else None
                detail = result.message
            self.core.finish(command.token, success, holding, detail)
            if self.core.state in LOOKING:
                self.look_until = time.monotonic() + self.look_dwell
            elif self.core.state == 'CHECKING_BIN':
                self.look_until = time.monotonic() + self.bin_check
        except Exception as exc:
            self.core.fail('Action result unavailable: ' + str(exc))
        self.clear(command)

    def clear(self, command):
        """Forget the active command and goal handle if they belong to `command`."""
        if self.command is not None and self.command.token == command.token:
            self.command, self.goal_handle = None, None


def main(args=None):
    # Keep the ROS context alive on Ctrl-C so that the cleanup below can still cancel
    # the active Nav2/arm goal (rclpy's own SIGINT handler would shut it down first).
    """Entry point: spin the scheduler node.

    On Ctrl-C the mission is stopped and active goals are cancelled before shutdown.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = SchedulerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.core.stop()
            node.cancel()
            node.pause_exploration_after_halt()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
