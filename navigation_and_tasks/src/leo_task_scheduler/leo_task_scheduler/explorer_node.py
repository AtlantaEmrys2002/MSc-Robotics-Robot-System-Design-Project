"""ROS 2 frontier explorer node (search for blocks, RQ4.1.1 / RQ4.4.1).

Interfaces:
  sub  /map                       nav_msgs/OccupancyGrid  (live slam_toolbox map)
  tf   map -> base_footprint      robot position
  sub  /explore/resume            std_msgs/Bool           True = explore, False = pause
  act  /navigate_to_pose          nav2_msgs NavigateToPose (frontier goals)
  srv  /task_scheduler/finish_input  std_srvs/Trigger    called once: search exhausted
                                  (only with repeat_search: false; by default the
                                  explorer starts a new search pass instead)
  pub  ~/status                   std_msgs/String (JSON)
  pub  ~/markers                  visualization_msgs/MarkerArray: area the camera has
                                  covered (green) and the current frontier goal (arrow)

It does nothing until the scheduler asks it to explore. When paused it cancels its own
Nav2 goal. Only one of {explorer, scheduler} sends Nav2 goals at a time.
"""
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .coverage import CameraCoverage
from .exploration import ExplorerLogic
from .frontier_exploration import FrontierExplorer, Grid

NO_BOUNDS = [float('nan')] * 4


class ExplorerNode(Node):
    """ROS 2 node 'frontier_explorer' (legacy explorer, launched with explorer:=legacy).

    Sends frontier goals to Nav2 while the scheduler requests exploration and reports the end
    of the search to /task_scheduler/finish_input (RQ4.1.1, RQ4.4.1).
    """
    def __init__(self):
        """Declare parameters, build the coverage and frontier logic and create the ROS interfaces."""
        super().__init__('frontier_explorer')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.map_max_age = float(p('map_max_age_sec', 15.0).value)
        self.goal_timeout = float(p('goal_timeout_sec', 90.0).value)
        self.server_timeout = float(p('server_timeout_sec', 10.0).value)
        bounds = list(p('bounds', NO_BOUNDS).value)
        bounds = None if all(math.isnan(v) for v in bounds) else bounds
        robot_radius = float(p('robot_radius_m', 0.25).value)
        # Camera used by perception to recognise blocks. Searching ends only when every
        # reachable free cell has been inside this range and field of view (RQ4.1.1).
        coverage = None
        if p('use_camera_coverage', True).value:
            coverage = CameraCoverage(range_m=float(p('camera_range_m', 2.0).value),
                                      fov_deg=float(p('camera_fov_deg', 80.0).value),
                                      robot_radius_m=robot_radius)
        explorer = FrontierExplorer(
            robot_radius_m=robot_radius,
            min_frontier_cells=int(p('min_frontier_cells', 5).value),
            bounds=bounds)
        self.logic = ExplorerLogic(
            explorer,
            empty_maps_required=int(p('empty_maps_required', 2).value),
            max_failures=int(p('max_frontier_failures', 8).value),
            blacklist_radius_m=float(p('blacklist_radius_m', 0.5).value),
            coverage=coverage,
            # Team decision: keep searching until the scheduler's time limit; when
            # everything has been covered, start a new pass instead of giving up.
            repeat_search=p('repeat_search', False).value)
        if min(self.map_max_age, self.goal_timeout, self.server_timeout) <= 0:
            raise ValueError('Timeouts must be positive')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, p('nav_action', '/navigate_to_pose').value)
        self.done_client = self.create_client(
            Trigger, p('search_done_service', '/task_scheduler/finish_input').value)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p('map_topic', '/map').value, self.on_map, map_qos)
        self.create_subscription(Bool, p('resume_topic', '/explore/resume').value,
                                 self.on_resume, 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 1)
        self.marker_period = float(p('marker_period_sec', 2.0).value)  # 0 disables
        self.last_markers = 0.0

        self.grid = None
        self.map_id = 0
        self.map_received = None
        self.token = 0             # increases on every goal and on pause
        self.goal_handle = None
        self.goal_sent_at = None
        self.report_pending = False
        self.report_in_flight = False
        self.last_warning = ''
        period = float(p('tick_period_sec', 1.0).value)
        self.create_timer(period, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Frontier explorer ready; waiting for /explore/resume')

    # ----- inputs ----------------------------------------------------------------------

    def on_map(self, msg):
        """Store a new SLAM map (map frame, planar origin only) and count the update."""
        if msg.header.frame_id != self.frame:
            self.warn_once('Ignoring map in frame %s' % msg.header.frame_id)
            return
        q = msg.info.origin.orientation
        try:
            if abs(q.x) > 0.01 or abs(q.y) > 0.01:
                raise ValueError('map origin must be planar')
            self.grid = Grid(msg.info.width, msg.info.height, msg.info.resolution,
                             msg.info.origin.position.x, msg.info.origin.position.y,
                             tuple(msg.data), 2.0 * math.atan2(q.z, q.w))
        except ValueError as exc:
            self.warn_once('Ignoring invalid map: %s' % exc)
            return
        self.map_id += 1
        self.map_received = time.monotonic()

    def on_resume(self, msg):
        """Handle /explore/resume: True resumes, False pauses and cancels the active goal."""
        if msg.data:
            if self.logic.resume():
                self.get_logger().info('Exploring')
        else:
            if self.logic.pause() is not None:
                self.cancel_goal()
            self.token += 1  # results of older goals are ignored from now on
            self.get_logger().info('Exploration paused')

    # ----- helpers ---------------------------------------------------------------------

    def warn_once(self, text):
        """Log a warning unless it repeats the previous one."""
        if text != self.last_warning:
            self.last_warning = text
            self.get_logger().warning(text)

    def robot_pose(self):
        """Robot pose (x, y, yaw) in the map frame from TF."""
        t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time())
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                2.0 * math.atan2(q.z, q.w))

    def cancel_goal(self):
        """Cancel the active Nav2 goal, if any."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.goal_sent_at = None

    def send_goal(self, goal):
        """Send a FrontierGoal to Nav2 as NavigateToPose."""
        self.token += 1
        token = self.token
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.frame
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(goal.x)
        msg.pose.pose.position.y = float(goal.y)
        msg.pose.pose.orientation.z = math.sin(goal.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(goal.yaw / 2.0)
        self.goal_sent_at = time.monotonic()
        self.nav.send_goal_async(msg).add_done_callback(
            lambda future: self.on_goal_response(future, token))
        self.get_logger().info('Frontier goal (%.2f, %.2f)' % (goal.x, goal.y))

    def on_goal_response(self, future, token):
        """Handle goal acceptance; cancels goals that are no longer current."""
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001 - report and treat as unreachable
            self.finish_goal(token, False, 'goal request failed: %s' % exc)
            return
        if token != self.token:
            if handle.accepted:
                handle.cancel_goal_async()  # paused while the goal was being accepted
            return
        if not handle.accepted:
            self.finish_goal(token, False, 'Nav2 rejected the frontier goal')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda done: self.on_result(done, token))

    def on_result(self, future, token):
        """Handle the Nav2 result of a frontier goal."""
        try:
            ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
        except Exception:  # noqa: BLE001
            ok = False
        self.finish_goal(token, ok, '' if ok else 'frontier not reached')

    def finish_goal(self, token, success, reason, force=False):
        """Finish the current goal (ignored for outdated tokens unless forced) and update the logic."""
        if token != self.token and not force:
            return
        self.goal_handle = None
        self.goal_sent_at = None
        if reason:
            self.get_logger().warning(reason)
        self.handle_search_end(self.logic.goal_finished(success))

    def handle_search_end(self, result):
        """React to ('done' | 'restart', reason) from the explorer logic."""
        if result is None:
            return
        kind, reason = result
        if kind == 'restart':
            self.get_logger().info('Search pass %d complete (%s); searching again'
                                   % (self.logic.passes - 1, reason))
        else:
            self.report_search_done()

    def report_search_done(self):
        """Mark the end of the search for reporting to the scheduler."""
        self.get_logger().info('Search exhausted: %s' % self.logic.done_reason)
        self.report_pending = True

    def send_report(self):
        """Call the scheduler's finish_input service (retried on the next tick if it fails)."""
        if self.report_in_flight or not self.done_client.service_is_ready():
            return
        self.report_in_flight = True

        def done(future):
            self.report_in_flight = False
            try:
                result = future.result()
                if result.success:
                    self.report_pending = False
                else:
                    self.warn_once('Scheduler refused search-done: ' + result.message)
                    self.report_pending = False  # e.g. mission already halted
            except Exception as exc:  # noqa: BLE001 - retry next tick
                self.warn_once('search-done call failed: %s' % exc)

        self.done_client.call_async(Trigger.Request()).add_done_callback(done)

    # ----- main loop -------------------------------------------------------------------

    def tick(self):
        """Timer callback: report, record coverage, handle goal timeouts, explore and publish status."""
        if self.report_pending:
            self.send_report()
        self.observe()
        if self.goal_sent_at is not None:
            limit = self.goal_timeout if self.goal_handle is not None else self.server_timeout
            if time.monotonic() - self.goal_sent_at > limit:
                token = self.token
                self.cancel_goal()
                self.token += 1  # a goal accepted after this point is cancelled on arrival
                self.finish_goal(token, False, 'frontier goal timed out', force=True)
        elif self.logic.running:
            self.explore_step()
        if self.marker_period > 0 and time.monotonic() - self.last_markers >= self.marker_period:
            self.last_markers = time.monotonic()
            self.publish_markers()
        self.status_pub.publish(String(data=json.dumps({
            **self.logic.snapshot(),
            'map_fresh': self.map_fresh(),
            'report_pending': self.report_pending,
        })))

    def observe(self):
        """Camera coverage is recorded all the time, including while delivering blocks."""
        if self.logic.coverage is None or self.logic.done or not self.map_fresh():
            return
        try:
            self.logic.observe(self.grid, *self.robot_pose())
        except TransformException:
            pass

    def publish_markers(self):
        """Camera coverage as green cells and the active frontier goal as an arrow (RViz)."""
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        cover = Marker()
        cover.header.frame_id, cover.header.stamp = self.frame, stamp
        cover.ns, cover.id, cover.type = 'coverage', 0, Marker.CUBE_LIST
        cover.pose.orientation.w = 1.0
        cov = self.logic.coverage
        if self.grid is not None and cov is not None and cov.resolution is not None:
            g = self.grid
            cover.scale.x = cover.scale.y = g.resolution
            cover.scale.z = 0.01
            cover.color.g, cover.color.a = 0.8, 0.35
            for i, value in enumerate(g.data):
                if 0 <= value <= 20:
                    wx, wy = g.world(i % g.width, i // g.width)
                    if cov.key(wx, wy) in cov.covered:
                        cover.points.append(Point(x=wx, y=wy, z=0.0))
        cover.action = Marker.ADD if cover.points else Marker.DELETE
        arr.markers.append(cover)
        goal = Marker()
        goal.header.frame_id, goal.header.stamp = self.frame, stamp
        goal.ns, goal.id, goal.type = 'frontier_goal', 0, Marker.ARROW
        target = self.logic.goal
        if target is None:
            goal.action = Marker.DELETE
        else:
            goal.action = Marker.ADD
            goal.pose.position.x, goal.pose.position.y = target.x, target.y
            goal.pose.position.z = 0.1
            goal.pose.orientation.z = math.sin(target.yaw / 2.0)
            goal.pose.orientation.w = math.cos(target.yaw / 2.0)
            goal.scale.x, goal.scale.y, goal.scale.z = 0.4, 0.08, 0.08
            goal.color.r, goal.color.g, goal.color.a = 1.0, 0.4, 1.0
        arr.markers.append(goal)
        self.marker_pub.publish(arr)

    def map_fresh(self):
        """True if a map was received within map_max_age_sec."""
        return self.grid is not None and self.map_received is not None and \
            time.monotonic() - self.map_received <= self.map_max_age

    def explore_step(self):
        """Choose and send the next frontier goal when map, Nav2 and TF are available."""
        if not self.map_fresh():
            self.warn_once('Waiting for a fresh /map')
            return
        if not self.nav.server_is_ready():
            self.warn_once('Waiting for the Nav2 action server')
            return
        try:
            x, y, _ = self.robot_pose()
        except TransformException as exc:
            self.warn_once('No %s -> %s transform: %s' % (self.frame, self.base_frame, exc))
            return
        action = self.logic.step(self.grid, self.map_id, x, y)
        if action is None:
            return
        if action[0] == 'goal':
            self.send_goal(action[1])
        else:
            self.handle_search_end(action)


def main(args=None):
    # Keep the ROS context alive on Ctrl-C so that the cleanup below can still cancel
    # the active Nav2/arm goal (rclpy's own SIGINT handler would shut it down first).
    """Entry point: spin the explorer node; on Ctrl-C pause and cancel the active goal."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = ExplorerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.logic.pause()
            node.cancel_goal()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
