"""Perception bridge: camera detections -> map-frame blocks/bins -> scheduler.

  sub  /perception/detections   leo_task_interfaces/DetectionArray  (Millicent's format:
                                {color: {h,s,v}, position: {x,y,z}, type}, positions
                                relative to the robot centre)
  sub  /map                     nav_msgs/OccupancyGrid               (for parking poses)
  tf   `<detection frame>` -> map, map -> base_footprint
  srv  /task_scheduler/submit_target, /task_scheduler/register_bin  (clients)

For every detection: decide block or bin from `type` (bin_types), group its HSV colour
into a colour class (colour.py), transform it to the map frame at the capture time, merge
it into a stable track (tracking.py), and once confirmed plan a base parking pose that keeps
the object within 250 mm of the arm base (approach.py, RQ1.2.1 / RQ1.3.1) before reporting
it. If no such pose exists the object is not reported and a warning names the reason.

The team chose red, green and blue. Each bin is registered under its colour name as soon as
it is confirmed (the scheduler's start-up survey waits for the bins), and each block is
submitted under its colour name, so the scheduler pairs them by name (colour_keys.py).
Colour similarity is the fallback when a colour cannot be named or the name disagrees.

  pub  ~/targets, ~/target_colours  every accepted block / bin and its colour name
                                    (for target_viz)
"""
import json
import math
import struct

import rclpy
from geometry_msgs.msg import PoseStamped
from leo_task_interfaces.msg import DetectionArray, Target
from leo_task_interfaces.srv import RegisterBin, SubmitTarget
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .approach import ApproachConfig, plan_approach
from .colour import HueClassifier
from .colour_keys import ColourKeys
from .frontier_exploration import Grid
from .geometry import apply_transform, disc_points, surface_to_centre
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
        # Perception measures the near surface of an object; its centre is this much further
        # along the line of sight (bin: about half its width; 0 if perception gives centres).
        self.centre_offset = {'bin': float(p('bin_centre_offset_m', 0.10).value),
                              'block': float(p('block_centre_offset_m', 0.02).value)}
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
        # Accepted blocks and bins (object_pose + approach_pose) for target_viz / logs.
        self.target_pub = self.create_publisher(Target, '~/targets', 10)
        # The team chose red, green and blue: blocks and bins are reported to the scheduler
        # under these names (similarity matching is the fallback for unnamed colours).
        self.keys = ColourKeys(list(p('colour_names', ['red', 'green', 'blue']).value),
                               list(p('colour_hues', [0.0, 60.0, 120.0]).value),
                               float(p('colour_name_tolerance', 25.0).value))
        self.colour_pub = self.create_publisher(String, '~/target_colours', 10)
        self.bins_shown = {}   # physical bin ident -> time last shown / registered
        # A bin whose position changed is registered again at most this often.
        self.bin_refresh_period = float(p('bin_refresh_period_sec', 1.0).value)
        # Bins (and podiums) lower than the lidar plane are not in the map: they are given
        # to the Nav2 costmaps as obstacle points (obstacle layer source "virtual" in
        # nav2_params.yaml). Radius 0 disables. The disc is smaller than the object so that
        # the parking pose next to it stays free in the costmap; inflation keeps paths away.
        self.obstacle_radius = {'bin': float(p('bin_obstacle_radius_m', 0.05).value),
                                'block': float(p('podium_obstacle_radius_m', 0.05).value)}
        self.obstacle_spacing = float(p('obstacle_point_spacing_m', 0.025).value)
        self.obstacle_height = float(p('obstacle_point_height_m', 0.10).value)
        self.obstacle_pub = self.create_publisher(PointCloud2, '~/virtual_obstacles', 1)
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
            px, py, pz = surface_to_centre(det.position.x, det.position.y, det.position.z,
                                           self.centre_offset[kind])
            x, y, _ = apply_transform(t.transform, px, py, pz)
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

        Colours known (red / green / blue): a bin is registered under its colour name as soon
        as it is confirmed (report_named_bins), and a block is submitted under its colour
        name, so the scheduler pairs them by name. A block whose colour cannot be named falls
        back to similarity matching: it is submitted under its track ID and its matched bin
        (tracking.update_aliases) is registered under the same key. A named block whose
        colour has no named bin yet also gets its similarity-matched bin, registered under
        the block's colour name. Objects without a valid parking pose are not reported
        (warning logged).
        """
        if self.waiting:
            self.process_waiting()
        if self.grid is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        robot = self.robot_xy() or (0.0, 0.0)
        self.publish_obstacles(robot)
        self.report_named_bins(now, robot)
        for track in self.tracker.due_reports(now):
            key = self.keys.key_for(self.tracker, track)   # colour_keys.py
            if key is None:
                continue   # that colour's bin is already registered by name
            cfg = self.block_cfg if track.kind == 'block' else self.bin_cfg
            approach = plan_approach(self.grid, (track.x, track.y), robot, cfg,
                                     self.others(track))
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
                req.target = Target(object_id=track.ident, color=key,
                                    shape=track.shape, object_pose=object_pose,
                                    approach_pose=approach_pose)
                future = self.submit.call_async(req)
                ident, shape = track.ident, track.shape
            else:
                if not self.register.service_is_ready():
                    continue
                req = RegisterBin.Request(color=key, bin_pose=object_pose,
                                          approach_pose=approach_pose)
                future = self.register.call_async(req)
                ident, shape = (getattr(track, 'alias_of', '') or track.ident), 'Bin'
            # Shown on ~/targets for target_viz: bins under their physical ID (bin_1, ...),
            # color = the scheduler's key, so a block and its bin share it.
            shown = Target(object_id=ident, color=key, shape=shape,
                           object_pose=object_pose, approach_pose=approach_pose)
            future.add_done_callback(
                lambda f, tr=track, n=now, s=shown: self.on_reply(f, tr, n, s))

    def name_of(self, track):
        """Colour name (red / green / blue / unknown) of a track; aliases use their bin's."""
        return self.keys.name_of(self.tracker, track)

    def report_named_bins(self, now, robot):
        """Register every confirmed bin under its colour name as soon as it is seen.

        The bins are next to the start (A6, C4) and the colours are known, so each bin is
        registered with the scheduler at once (RQ4.3.1); the scheduler's start-up survey
        waits for them. Bins whose colour cannot be named are only shown (target_viz) and
        are matched to blocks by colour similarity instead (report()).
        """
        _, unnamed, doubled = self.keys.named_bins(self.tracker)
        for track in unnamed:
            self.show_bin(now, robot, track.ident, track)
        for name in doubled:
            self.warn_once('samename:' + name,
                           'Two bins look %s; using the one seen most often' % name)
        for name, track in self.keys.bins_to_register(self.tracker):
            last = self.bins_shown.get(track.ident)
            if last is not None and now - last < self.bin_refresh_period:
                continue
            self.bins_shown[track.ident] = now
            approach = plan_approach(self.grid, (track.x, track.y), robot, self.bin_cfg,
                                     self.others(track))
            if approach is None:
                self.warn_once('approach:' + track.ident,
                               'No parking pose within %.0f mm of the arm for the %s bin at '
                               '(%.2f, %.2f); not registered (RQ1.3.1)'
                               % (self.bin_cfg.max_reach_m * 1000, name, track.x, track.y))
                self.show_bin(now, robot, track.ident, track, force=True)
                continue
            if not self.register.service_is_ready():
                continue
            object_pose = self.pose(track.x, track.y, 0.0, track.last_seen)
            approach_pose = self.pose(approach.x, approach.y, approach.yaw, track.last_seen)
            future = self.register.call_async(RegisterBin.Request(
                color=name, bin_pose=object_pose, approach_pose=approach_pose))
            shown = Target(object_id=track.ident, color=name, shape='Bin',
                           object_pose=object_pose, approach_pose=approach_pose)
            future.add_done_callback(lambda f, tr=track, nm=name, sh=shown:
                                     self.on_named_bin_reply(f, tr, nm, sh))

    def others(self, track):
        """[(x, y, keep-out radius)] of the confirmed bins and blocks other than `track`
        (for an alias: other than its physical bin), for plan_approach: objects lower than
        the lidar plane are not in the map, so the parking pose must avoid them itself."""
        own = getattr(track, 'alias_of', '') or track.ident
        out = []
        for t in list(self.tracker.bins.values()) + list(self.tracker.blocks):
            if t.ident == own or t.hits < self.tracker.min_hits:
                continue
            cfg = self.bin_cfg if t.kind == 'bin' else self.block_cfg
            out.append((t.x, t.y, cfg.keepout_radius_m))
        return out

    def obstacle_points(self, robot):
        """[(x, y)] obstacle points for confirmed bins and blocks (podiums), map frame.

        An object closer than 0.25 m to the robot centre is left out: the robot is standing
        there, so it cannot be real, and marking it would trap the robot in the costmap.
        """
        points = []
        tracks = list(self.tracker.bins.values()) + list(self.tracker.blocks)
        for track in tracks:
            radius = self.obstacle_radius[track.kind]
            if radius <= 0 or track.hits < self.tracker.min_hits:
                continue
            if math.hypot(track.x - robot[0], track.y - robot[1]) < 0.25:
                continue
            points += disc_points(track.x, track.y, radius, self.obstacle_spacing)
        return points

    def publish_obstacles(self, robot):
        """Publish the obstacle points as a PointCloud2 (x, y, z float32) in the map frame.

        The stamp is left at zero ("latest transform"): the costmaps keep only the newest
        cloud and mark it again on every update, so an object that moved is moved there too.
        """
        points = self.obstacle_points(robot)
        if not points:
            return
        msg = PointCloud2()
        msg.header.frame_id = self.frame
        msg.height, msg.width = 1, len(points)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = 12, 12 * len(points)
        msg.data = b''.join(struct.pack('<fff', x, y, self.obstacle_height)
                            for x, y in points)
        self.obstacle_pub.publish(msg)

    def on_named_bin_reply(self, future, track, name, shown):
        """Remember a bin accepted under its colour name, and show it."""
        try:
            reply = future.result()
        except Exception as exc:  # noqa: BLE001 - retried on the next report period
            self.get_logger().warning('Registering the %s bin failed: %s' % (name, exc))
            return
        if not reply.accepted:
            self.warn_once('rejected:%s:%s' % (name, reply.message),
                           'Scheduler rejected the %s bin: %s' % (name, reply.message))
            return
        self.keys.accepted(name, track)
        self.target_pub.publish(shown)
        self.publish_colour(track, shown.object_id)
        self.get_logger().info('Registered the %s bin (%s) at (%.2f, %.2f)'
                               % (name, track.ident, track.x, track.y))

    def show_bin(self, now, robot, ident, track, force=False):
        """Show a bin on ~/targets without registering it (display only, target_viz)."""
        last = self.bins_shown.get(ident)
        if not force and last is not None and now - last < self.tracker.report_period:
            return
        self.bins_shown[ident] = now
        approach = plan_approach(self.grid, (track.x, track.y), robot, self.bin_cfg,
                                 self.others(track))
        object_pose = self.pose(track.x, track.y, 0.0, track.last_seen)
        approach_pose = (self.pose(approach.x, approach.y, approach.yaw, track.last_seen)
                         if approach is not None else object_pose)
        self.target_pub.publish(Target(object_id=ident, color='', shape='Bin',
                                       object_pose=object_pose, approach_pose=approach_pose))
        self.publish_colour(track, ident)

    def publish_colour(self, track, object_id):
        """Publish the colour name and mean hue of a reported target on ~/target_colours.

        A bin entry may be an alias for a physical bin (tracking.update_aliases), so the
        colour is taken from that bin's track.
        """
        source = self.tracker.bins.get(getattr(track, 'alias_of', ''), track)
        feature = getattr(source, 'feature', None)
        name = self.name_of(track)
        hue = round(feature.hue, 1) if feature is not None and feature.chromatic else None
        self.colour_pub.publish(String(data=json.dumps(
            {'object_id': object_id, 'colour': name, 'hue': hue})))

    def on_reply(self, future, track, now, shown=None):
        """Handle the scheduler's reply; mark the track as accepted or log the rejection reason."""
        try:
            reply = future.result()
        except Exception as exc:  # noqa: BLE001 - retried on the next report period
            self.get_logger().warning('Report of %s failed: %s' % (track.ident, exc))
            return
        if reply.accepted:
            self.tracker.mark_reported(track, now, accepted=True)
            if shown is not None:
                self.target_pub.publish(shown)  # ~/targets, read by target_viz
                self.publish_colour(track, shown.object_id)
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
