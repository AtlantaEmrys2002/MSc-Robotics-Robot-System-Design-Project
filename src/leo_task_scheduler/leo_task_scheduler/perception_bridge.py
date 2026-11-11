"""Perception bridge: camera detections -> map-frame blocks/bins -> scheduler.

  sub  /perception/detections   leo_task_interfaces/DetectionArray  (Millicent's format:
                                {color: {h,s,v}, position: {x,y,z}, type}, positions
                                relative to the robot centre)
  sub  /map                     nav_msgs/OccupancyGrid               (for parking poses)
  tf   `<detection frame>` -> map, map -> base_footprint
  srv  /task_scheduler/submit_target, /task_scheduler/register_bin  (clients)

For every detection: decide block or bin from `type` (bin_types), group its HSV colour
into a colour class (colour.py; colours are not known in advance), transform it to the map
frame at the capture time, merge it into a stable track (tracking.py), and once confirmed
plan a base parking pose that keeps the object within 250 mm of the arm base (approach.py,
RQ1.2.1 / RQ1.3.1) before reporting it.
If no such pose exists the object is not reported and a warning names the reason.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from leo_task_interfaces.msg import DetectionArray, Target
from leo_task_interfaces.srv import RegisterBin, SubmitTarget
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .approach import ApproachConfig, plan_approach
from .colour import HueClassifier
from .frontier_exploration import Grid
from .geometry import apply_transform  # noqa: F401  (re-exported for tests)
from .tracking import DetectionTracker


class PerceptionBridge(Node):
    """ROS 2 node 'perception_bridge': camera detections -> stable map-frame targets -> scheduler.

    Subscribes to /perception/detections and /map, transforms each detection to the map
    frame at its capture time, tracks it (tracking.py), plans a parking pose (approach.py,
    RQ1.2.1 / RQ1.3.1) and reports blocks and bins through the scheduler's
    submit_target and register_bin services.
    """
    def __init__(self):
        """Declare parameters (colour grouping, tracking, robot/arm geometry), create TF, clients, subscriptions and timers.

        Logs an error at start-up if the configured geometry cannot meet the 250 mm limit.
        """
        super().__init__('perception_bridge')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        # How long a detection frame may wait for its TF before it is dropped.
        self.tf_timeout = float(p('tf_timeout_sec', 0.5).value)
        # Millicent's positions are "relative to the centre of the robot".
        self.default_frame = p('default_frame', 'base_link').value
        self.bin_types = {t.strip().lower() for t in p('bin_types', ['Bin']).value}
        self.classifier = HueClassifier(
            hue_max=float(p('hue_max', 180.0).value),
            sv_max=float(p('sv_max', 255.0).value),
            hue_tolerance=float(p('hue_tolerance', 10.0).value),
            min_saturation=float(p('min_saturation', 60.0).value),
            dark_value=float(p('dark_value', 50.0).value),
            bright_value=float(p('bright_value', 200.0).value))
        self.tracker = DetectionTracker(
            assoc_radius_m=float(p('assoc_radius_m', 0.3).value),
            min_hits=int(p('min_hits', 3).value),
            bin_exclusion_radius_m=float(p('bin_exclusion_radius_m', 0.35).value),
            robot_exclusion_radius_m=float(p('robot_exclusion_radius_m', 0.45).value),
            report_period_s=float(p('report_period_sec', 3.0).value),
            # Colours are unknown: a block whose label has no same-label bin goes to the
            # bin with the most similar colour (one-to-one once all bins are seen).
            expected_bins=int(p('expected_bins', 3).value),
            alias_max_distance=float(p('bin_match_max_distance', 0.25).value),
            alias_sure_distance=float(p('bin_match_sure_distance', 0.08).value),
            colour_space=(self.classifier.hue_max, self.classifier.sv_max,
                          self.classifier.min_s, self.classifier.dark_v))
        common = dict(length_m=float(p('robot_length_m', 0.425).value),
                      width_m=float(p('robot_width_m', 0.448).value),
                      padding_m=float(p('footprint_padding_m', 0.02).value),
                      arm_x_m=float(p('arm_base_x_m', 0.15).value),
                      max_reach_m=float(p('max_reach_m', 0.25).value))
        self.block_cfg = ApproachConfig(keepout_radius_m=float(p('podium_radius_m', 0.15).value),
                                        **common)
        self.bin_cfg = ApproachConfig(keepout_radius_m=float(p('bin_radius_m', 0.15).value),
                                      **common)
        for name, cfg in (('blocks', self.block_cfg), ('bins', self.bin_cfg)):
            if cfg.min_standoff > cfg.max_standoff:
                self.get_logger().error(
                    'RQ1.2.1/RQ1.3.1 cannot be met for %s: robot front + keep-out needs %.3f m '
                    'but arm_base_x + max_reach is %.3f m. Check arm mounting / podium size.'
                    % (name, cfg.min_standoff, cfg.max_standoff))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Detection frames whose TF (at the image time) has not arrived yet. They are
        # retried instead of blocking in a TF wait: a blocking wait on this single-threaded
        # executor also stops TF from arriving, and once it starts every later frame
        # fails too (found in CI: all detections lost after the first late TF).
        self.waiting = []
        self.submit = self.create_client(
            SubmitTarget, p('submit_service', '/task_scheduler/submit_target').value)
        self.register = self.create_client(
            RegisterBin, p('register_service', '/task_scheduler/register_bin').value)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p('map_topic', '/map').value, self.on_map, map_qos)
        self.create_subscription(DetectionArray,
                                 p('detections_topic', '/perception/detections').value,
                                 self.on_detections, 10)
        self.grid = None
        self.warned = set()
        self.stats = {'frames': 0, 'tf_failures': 0}
        stats_period = float(p('stats_period_sec', 10.0).value)  # 0 disables
        if stats_period > 0:
            self.create_timer(stats_period, self.log_stats)
        self.create_timer(float(p('report_period_check_sec', 0.5).value), self.report)
        self.get_logger().info('Perception bridge ready')

    # ----- inputs ----------------------------------------------------------------------

    def warn_once(self, key, text):
        """Log a warning only the first time `key` is seen."""
        if key not in self.warned:
            self.warned.add(key)
            self.get_logger().warning(text)

    def on_map(self, msg):
        """Store the latest occupancy grid (map frame only) for parking-pose planning."""
        if msg.header.frame_id != self.frame:
            return
        q = msg.info.origin.orientation
        try:
            self.grid = Grid(msg.info.width, msg.info.height, msg.info.resolution,
                             msg.info.origin.position.x, msg.info.origin.position.y,
                             tuple(msg.data), 2.0 * math.atan2(q.z, q.w))
        except ValueError as exc:
            self.warn_once('map', 'Ignoring invalid map: %s' % exc)

    def robot_xy(self):
        """Current robot position (x, y) in the map frame from TF, or None if unavailable."""
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time())
            return t.transform.translation.x, t.transform.translation.y
        except TransformException:
            return None

    def log_stats(self):
        """Periodically log frame counts, TF failures and bin tracks, then reset the counters."""
        bins = {c: t.hits for c, t in self.tracker.bins.items()}
        self.get_logger().info('Last period: %d detection frames, %d without TF; bin tracks '
                               '(colour: hits) %s; accepted bins %s'
                               % (self.stats['frames'], self.stats['tf_failures'], bins,
                                  sorted(self.tracker.bin_reported)))
        self.stats = {'frames': 0, 'tf_failures': 0}

    def on_detections(self, msg):
        """Queue a non-empty DetectionArray and process all frames whose TF is available."""
        if not msg.detections:
            return
        self.stats['frames'] += 1
        self.waiting.append(msg)
        self.process_waiting()

    def process_waiting(self):
        """Use every waiting frame whose TF is available; drop those older than tf_timeout."""
        now_ns = self.get_clock().now().nanoseconds
        still = []
        for msg in self.waiting:
            result = self.handle_frame(msg)
            if result == 'later':
                age = (now_ns - Time.from_msg(msg.header.stamp).nanoseconds) * 1e-9
                if age <= self.tf_timeout:
                    still.append(msg)
                else:
                    self.stats['tf_failures'] += 1
                    self.warn_once('tf:' + (msg.header.frame_id or self.default_frame),
                                   'No TF at detection time within %.1f s; frame dropped '
                                   '(check clocks / TF rate)' % self.tf_timeout)
        self.waiting = still[-20:]

    def handle_frame(self, msg):
        """Track the detections of one frame. Returns 'done' or 'later' (TF not there yet)."""
        frame = msg.header.frame_id or self.default_frame
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            # No capture time: use the latest TF. Fine while the robot is still; while it
            # moves, the position is off by (speed x processing delay).
            self.warn_once('nostamp', 'Detections have no header.stamp; using the latest '
                           'TF (ask perception to stamp the image capture time)')
            stamp = self.get_clock().now()
            lookup_time = Time()
        else:
            lookup_time = stamp
        try:
            t = self.tf_buffer.lookup_transform(self.frame, frame, lookup_time)
        except TransformException:
            if lookup_time.nanoseconds == 0:
                self.stats['tf_failures'] += 1
                return 'done'   # no TF at all: nothing to wait for
            return 'later'
        robot = self.robot_xy()
        stamp_s = stamp.nanoseconds * 1e-9
        for det in msg.detections:
            kind = 'bin' if det.type.strip().lower() in self.bin_types else 'block'
            colour = self.classifier.classify(det.color.h, det.color.s, det.color.v)
            x, y, _ = apply_transform(t.transform, det.position.x, det.position.y,
                                      det.position.z)
            track = self.tracker.add(kind, colour, x, y, stamp_s, robot,
                                     hsv=(det.color.h, det.color.s, det.color.v))
            if track is not None and kind == 'block':
                track.shape = det.type.strip()
        return 'done'

    # ----- reporting -------------------------------------------------------------------

    def pose(self, x, y, yaw, stamp_s):
        """Build a PoseStamped in the map frame with the given yaw and timestamp (s)."""
        msg = PoseStamped()
        msg.header.frame_id = self.frame
        msg.header.stamp = Time(nanoseconds=int(stamp_s * 1e9)).to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def report(self):
        """Timer callback: send due blocks and bins to the scheduler.

        Objects without a valid parking pose are not reported (warning logged). A block is
        submitted with its track ID as the colour key, so its matched bin is registered under
        the same key.
        """
        if self.waiting:
            self.process_waiting()
        if self.grid is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        robot = self.robot_xy() or (0.0, 0.0)
        for track in self.tracker.due_reports(now):
            cfg = self.block_cfg if track.kind == 'block' else self.bin_cfg
            approach = plan_approach(self.grid, (track.x, track.y), robot, cfg)
            if approach is None:
                self.warn_once('approach:' + track.ident,
                               'No parking pose within %.0f mm of the arm for %s at (%.2f, %.2f);'
                               ' not reported (RQ1.2.1/RQ1.3.1)'
                               % (cfg.max_reach_m * 1000, track.ident, track.x, track.y))
                self.tracker.mark_reported(track, now, accepted=False)  # retry later
                continue
            self.tracker.mark_reported(track, now, accepted=False)
            object_pose = self.pose(track.x, track.y, 0.0, track.last_seen)
            approach_pose = self.pose(approach.x, approach.y, approach.yaw, track.last_seen)
            if track.kind == 'block':
                if not self.submit.service_is_ready():
                    continue
                req = SubmitTarget.Request()
                # Colour key = block ID: its bin is registered under the same key
                # (tracking.update_aliases), whatever hue class the bin fell into.
                req.target = Target(object_id=track.ident, color=track.ident,
                                    shape=track.shape, object_pose=object_pose,
                                    approach_pose=approach_pose)
                future = self.submit.call_async(req)
            else:
                if not self.register.service_is_ready():
                    continue
                req = RegisterBin.Request(color=track.color, bin_pose=object_pose,
                                          approach_pose=approach_pose)
                future = self.register.call_async(req)
            future.add_done_callback(lambda f, tr=track, n=now: self.on_reply(f, tr, n))

    def on_reply(self, future, track, now):
        """Handle the scheduler's reply; mark the track as accepted or log the rejection reason."""
        try:
            reply = future.result()
        except Exception as exc:  # noqa: BLE001 - retried on the next report period
            self.get_logger().warning('Report of %s failed: %s' % (track.ident, exc))
            return
        if reply.accepted:
            self.tracker.mark_reported(track, now, accepted=True)
            self.get_logger().info('Reported %s %s (%.2f, %.2f)'
                                   % (track.kind, track.ident, track.x, track.y))
        else:
            self.warn_once('rejected:%s:%s' % (track.ident, reply.message),
                           'Scheduler rejected %s: %s' % (track.ident, reply.message))


def main(args=None):
    """Entry point: spin the perception bridge node."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = PerceptionBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
