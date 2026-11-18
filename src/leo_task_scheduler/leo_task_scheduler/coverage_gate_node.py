"""ROS 2 node: camera-coverage gate in front of explore_lite (see coverage_gate.py).

Interfaces:
  sub  /map                         nav_msgs/OccupancyGrid  live SLAM map
  tf   map -> base_footprint        robot pose (camera coverage)
  sub  /explore/resume              std_msgs/Bool   from the scheduler (True = explore)
  pub  /explore/coverage_map        nav_msgs/OccupancyGrid  map given to explore_lite
                                    (explore_lite: costmap_topic)
  pub  /explore_lite/resume         std_msgs/Bool   to explore_lite (its explore/resume,
                                    remapped in the launch file)
  sub  /explore/status              explore_lite_msgs/ExploreStatus
  srv  /task_scheduler/finish_input std_srvs/Trigger  only with repeat_search: false
  pub  ~/status                     std_msgs/String (JSON)
  pub  ~/markers                    visualization_msgs/MarkerArray: camera coverage (green)

explore_lite itself sends the Nav2 goals; this node never does.
"""
import json
import math
import time

import rclpy
from explore_lite_msgs.msg import ExploreStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .coverage import CameraCoverage
from .coverage_gate import CoverageGate
from .frontier_exploration import Grid

NO_BOUNDS = [float('nan')] * 4


class CoverageGateNode(Node):
    """ROS 2 node 'explore_coverage': camera-coverage gate between the scheduler and explore_lite.

    Publishes the coverage map on /explore/coverage_map (given to explore_lite), relays
    /explore/resume to /explore_lite/resume only when it changes, and calls
    /task_scheduler/finish_input when explore_lite reports that exploration is complete
    (RQ4.1.1, RQ4.4.1). Status and RViz markers are published on ~/status and ~/markers.
    """
    def __init__(self):
        """Declare parameters (camera range/FOV, bounds, repeat_search) and create the ROS interfaces."""
        super().__init__('explore_coverage')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.map_max_age = float(p('map_max_age_sec', 15.0).value)
        self.restart_delay = float(p('restart_delay_sec', 1.5).value)
        bounds = list(p('bounds', NO_BOUNDS).value)
        bounds = None if all(math.isnan(v) for v in bounds) else bounds
        coverage = None
        if p('use_camera_coverage', True).value:
            coverage = CameraCoverage(range_m=float(p('camera_range_m', 2.0).value),
                                      fov_deg=float(p('camera_fov_deg', 80.0).value),
                                      robot_radius_m=float(p('robot_radius_m', 0.25).value))
        self.gate = CoverageGate(coverage, bounds=bounds,
                                 repeat_search=p('repeat_search', False).value,
                                 min_pass_sec=float(p('min_pass_sec', 15.0).value))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p('map_topic', '/map').value, self.on_map,
                                 map_qos)
        self.create_subscription(Bool, p('request_topic', '/explore/resume').value,
                                 self.on_request, 10)
        self.create_subscription(ExploreStatus,
                                 p('explore_status_topic', '/explore/status').value,
                                 self.on_status, status_qos)
        self.map_pub = self.create_publisher(
            OccupancyGrid, p('coverage_map_topic', '/explore/coverage_map').value, 1)
        self.resume_pub = self.create_publisher(
            Bool, p('explore_lite_resume_topic', '/explore_lite/resume').value, 10)
        self.done_client = self.create_client(
            Trigger, p('search_done_service', '/task_scheduler/finish_input').value)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 1)
        self.marker_period = float(p('marker_period_sec', 2.0).value)  # 0 disables

        self.grid = None
        self.map_msg = None
        self.map_received = None
        self.resume_at = None
        self.report_pending = False
        self.report_in_flight = False
        self.last_markers = 0.0
        self.last_warning = ''
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(float(p('publish_period_sec', 1.0).value), self.tick, clock=steady)
        self.get_logger().info('Coverage gate ready; explore_lite gets a map on the first '
                               '/explore/resume')

    # ----- inputs ----------------------------------------------------------------------

    def on_map(self, msg):
        """Store a new SLAM map (map frame, planar origin only)."""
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
        self.map_msg = msg
        self.map_received = time.monotonic()

    def on_request(self, msg):
        """Handle a pause/resume request from the scheduler."""
        self.run(self.gate.request(msg.data, time.monotonic()))
        self.get_logger().info('Exploration %s' % ('requested' if msg.data else 'paused'))

    def on_status(self, msg):
        """Handle an explore_lite status message."""
        self.run(self.gate.status(msg.status, time.monotonic()))

    # ----- actions ---------------------------------------------------------------------

    def run(self, actions):
        """Execute the actions returned by CoverageGate."""
        for action in actions:
            kind = action[0]
            if kind == 'forward':
                self.resume_at = None
                self.resume_pub.publish(Bool(data=action[1]))
            elif kind == 'new_pass':
                self.get_logger().info('Search pass %d complete; searching again'
                                       % (self.gate.passes - 1))
                self.observe()
                self.publish_map()
            elif kind == 'resume_later':
                self.resume_at = time.monotonic() + self.restart_delay
            elif kind == 'search_done':
                self.get_logger().info('Search exhausted (explore_lite: no frontier left)')
                self.report_pending = True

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

    def map_fresh(self):
        """True if a map was received within map_max_age_sec."""
        return self.grid is not None and \
            time.monotonic() - self.map_received <= self.map_max_age

    def observe(self):
        """Record camera coverage from the current robot pose (skipped without a fresh map or TF)."""
        if not self.map_fresh():
            return
        try:
            self.gate.observe(self.grid, *self.robot_pose())
        except TransformException:
            pass

    def publish_map(self):
        """Publish the coverage map for explore_lite once exploration has been requested."""
        if not self.gate.released or self.grid is None:
            return
        out = OccupancyGrid()
        out.header.frame_id = self.frame
        out.header.stamp = self.get_clock().now().to_msg()
        out.info = self.map_msg.info
        out.data = list(self.gate.search_map(self.grid))
        self.map_pub.publish(out)

    def send_report(self):
        """Call the scheduler's finish_input service (retried on the next tick if it fails)."""
        if self.report_in_flight or not self.done_client.service_is_ready():
            return
        self.report_in_flight = True

        def done(future):
            self.report_in_flight = False
            try:
                result = future.result()
                if not result.success:
                    self.warn_once('Scheduler refused search-done: ' + result.message)
                self.report_pending = False
            except Exception as exc:  # noqa: BLE001 - retry next tick
                self.warn_once('search-done call failed: %s' % exc)

        self.done_client.call_async(Trigger.Request()).add_done_callback(done)

    # ----- main loop -------------------------------------------------------------------

    def tick(self):
        """Timer callback: update coverage, publish the map, resume after a delay, report and publish status."""
        self.observe()
        self.publish_map()
        if self.resume_at is not None and time.monotonic() >= self.resume_at:
            self.resume_at = None
            if self.gate.want and not self.gate.done:
                self.resume_pub.publish(Bool(data=True))
        if self.report_pending:
            self.send_report()
        if self.marker_period > 0 and time.monotonic() - self.last_markers >= self.marker_period:
            self.last_markers = time.monotonic()
            self.publish_markers()
        snap = self.gate.snapshot()
        if self.grid is not None:
            snap['covered_fraction'] = round(self.gate.covered_fraction(self.grid), 3)
        snap['map_fresh'] = self.map_fresh()
        self.status_pub.publish(String(data=json.dumps(snap)))

    def publish_markers(self):
        """Publish the covered cells as green cubes for RViz."""
        cov = self.gate.coverage
        marker = Marker()
        marker.header.frame_id = self.frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id, marker.type = 'coverage', 0, Marker.CUBE_LIST
        marker.pose.orientation.w = 1.0
        if self.grid is not None and cov is not None and cov.resolution is not None:
            g = self.grid
            marker.scale.x = marker.scale.y = g.resolution
            marker.scale.z = 0.01
            marker.color.g, marker.color.a = 0.8, 0.35
            for i, value in enumerate(g.data):
                if 0 <= value <= 20:
                    wx, wy = g.world(i % g.width, i // g.width)
                    if cov.key(wx, wy) in cov.covered:
                        marker.points.append(Point(x=wx, y=wy, z=0.0))
        marker.action = Marker.ADD if marker.points else Marker.DELETE
        self.marker_pub.publish(MarkerArray(markers=[marker]))


def main(args=None):
    """Entry point: spin the coverage gate node."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = CoverageGateNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
