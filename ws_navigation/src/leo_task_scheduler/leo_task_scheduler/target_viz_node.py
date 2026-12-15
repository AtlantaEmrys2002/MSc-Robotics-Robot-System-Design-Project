"""ROS 2 node: table, CSV and markers of every object_pose and approach_pose.

Interfaces:
  sub  /perception_bridge/targets  leo_task_interfaces/Target  every block or bin the
                                   scheduler accepted (bins: object_id "bin:<colour>",
                                   shape "Bin")
  sub  /task_scheduler/status      std_msgs/String (JSON)  phase, active / completed blocks
  sub  /perception_bridge/target_colours  std_msgs/String (JSON) measured colour name
                                   (red / green / blue / unknown) of each target
  tf   map -> base_footprint       robot pose (distance to the approach pose)
  pub  ~/markers                   visualization_msgs/MarkerArray (RViz, map frame)
  csv  ~/.ros/target_log/targets_<date>_<time>.csv  one row per report / status change
  log  the target table every `table_period_sec`

Marker legend (RViz and Gazebo): cube = block (object_pose), flat cylinder = bin,
small sphere + heading line = approach_pose (where the base parks), thin line = which
approach belongs to which object, small dots = earlier object estimates (drift trail),
white line (RViz) = robot -> the approach_pose it is driving to now (the active block's
while going to it, its bin's while carrying it). Blocks and bins are drawn in their
measured colour (red / green / blue); a dashed line joins every block to the bin the
robot will put it in, and a summary next to the bins shows each pair with a tick or a
cross (MISMATCH = the block would go into a bin of another colour). Completed blocks are
drawn faded.

Gazebo (optional, gazebo_markers:=true): the same markers are sent to the Gazebo
`/marker_array` service with gz-transport (python3-gz-transport13). The map origin is
placed at `gazebo_map_origin` = [x, y, yaw] in the Gazebo world (the robot's spawn pose
when SLAM starts at the spawn point).
"""
import colorsys
import csv
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Point
from leo_task_interfaces.msg import Target
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .target_log import CSV_HEADER, TargetLog, map_to_world
from .turn_log import PHASES

GREY = (0.55, 0.55, 0.55)
# Display colours of the colour names sent by the perception bridge.
NAMED_RGB = {'red': (0.95, 0.12, 0.12), 'green': (0.10, 0.80, 0.25),
             'blue': (0.15, 0.40, 1.00), 'unknown': GREY}


def yaw_of(q):
    """Heading (rad) of a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def palette(index):
    """Distinct, saturated RGB colour for the n-th block."""
    hue = (index * 0.618034) % 1.0
    return colorsys.hsv_to_rgb(hue, 0.85, 0.95)


class GazeboMarkers:
    """Send simple markers to Gazebo Sim through gz-transport (no-op if unavailable)."""

    def __init__(self, logger, service, origin, lifetime_sec):
        """Import gz-transport lazily; log once and disable itself if it is missing."""
        self.logger, self.service, self.origin = logger, service, origin
        self.lifetime = lifetime_sec
        self.ok = False
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.marker_pb2 import Marker as GzMarker
            from gz.msgs10.marker_v_pb2 import Marker_V
            from gz.transport13 import Node as GzNode
        except ImportError as exc:
            logger.warning('Gazebo markers disabled: gz-transport Python bindings not found '
                           '(%s). Install python3-gz-transport13.' % exc)
            return
        self.Boolean, self.GzMarker, self.Marker_V = Boolean, GzMarker, Marker_V
        self.node = GzNode()
        self.ok = True
        self.failed_once = False

    def _marker(self, ns, mid, mtype, rgb, alpha=1.0):
        m = self.GzMarker()
        m.ns, m.id, m.action, m.type = ns, mid, self.GzMarker.ADD_MODIFY, mtype
        m.visibility = self.GzMarker.GUI
        m.lifetime.sec = int(self.lifetime)
        m.lifetime.nsec = int((self.lifetime % 1.0) * 1e9)
        for c in (m.material.ambient, m.material.diffuse):
            c.r, c.g, c.b, c.a = rgb[0], rgb[1], rgb[2], alpha
        m.pose.orientation.w = 1.0
        return m

    def _place(self, m, x, y, z, yaw=0.0):
        wx, wy, wyaw = map_to_world(x, y, yaw, self.origin)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = wx, wy, z
        m.pose.orientation.z, m.pose.orientation.w = math.sin(wyaw / 2), math.cos(wyaw / 2)

    def _line(self, m, points):
        for x, y, z in points:
            wx, wy, _ = map_to_world(x, y, 0.0, self.origin)
            p = m.point.add()
            p.x, p.y, p.z = wx, wy, z

    def send(self, items):
        """items: list of (entry, rgb) from TargetViz. Returns True if Gazebo accepted."""
        if not self.ok:
            return False
        G = self.GzMarker
        req = self.Marker_V()
        for i, (e, rgb) in enumerate(items):
            base = i * 10
            if e.kind == 'block':
                m = self._marker('targets', base, G.BOX, rgb)
                m.scale.x = m.scale.y = m.scale.z = 0.08
                self._place(m, e.obj[0], e.obj[1], 0.30)
            else:
                m = self._marker('targets', base, G.CYLINDER, rgb, 0.6)
                m.scale.x = m.scale.y = 0.30
                m.scale.z = 0.02
                self._place(m, e.obj[0], e.obj[1], 0.01)
            req.marker.append(m)
            ax, ay, ayaw = e.approach
            m = self._marker('targets', base + 1, G.SPHERE, rgb, 0.8)
            m.scale.x = m.scale.y = m.scale.z = 0.08
            self._place(m, ax, ay, 0.05)
            req.marker.append(m)
            m = self._marker('targets', base + 2, G.LINE_LIST, rgb)
            self._line(m, [(ax, ay, 0.05),
                           (ax + 0.3 * math.cos(ayaw), ay + 0.3 * math.sin(ayaw), 0.05),
                           (ax, ay, 0.05), (e.obj[0], e.obj[1], 0.05)])
            req.marker.append(m)
            m = self._marker('targets', base + 3, G.TEXT, (1.0, 1.0, 1.0))
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.text = '%s (%s)' % (e.object_id, e.status)
            self._place(m, e.obj[0], e.obj[1], 0.55)
            req.marker.append(m)
        if not req.marker:
            return True
        try:
            result, _ = self.node.request(self.service, req, self.Marker_V, self.Boolean, 300)
        except Exception as exc:  # noqa: BLE001 - visualisation must never stop the node
            result = False
            if not self.failed_once:
                self.logger.warning('Gazebo marker request failed: %s' % exc)
        if not result and not self.failed_once:
            self.failed_once = True
            self.logger.warning('Gazebo did not accept markers on %s (is Gazebo Sim running?)'
                                % self.service)
        return bool(result)


class TargetViz(Node):
    """ROS 2 node 'target_viz': logs and draws object_pose / approach_pose over time."""

    def __init__(self):
        """Declare parameters, open the CSV file, create subscriptions, publisher and timers."""
        super().__init__('target_viz')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.log = TargetLog(history_length=int(p('history_length', 50).value),
                             move_epsilon_m=float(p('move_epsilon_m', 0.01).value))
        self.log_unchanged = bool(p('log_unchanged_reports', True).value)
        self.text_size = float(p('text_size_m', 0.22).value)  # RViz label height [m]
        # Where the block -> bin summary starts, relative to the lowest bin [x, y] (m).
        self.summary_offset = [float(v) for v in p('summary_offset_m', [0.0, -0.6]).value]
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Target, p('targets_topic', '/perception_bridge/targets').value,
                                 self.on_target, 10)
        self.create_subscription(String, p('status_topic', '/task_scheduler/status').value,
                                 self.on_status, 10)
        self.create_subscription(
            String, p('colours_topic', '/perception_bridge/target_colours').value,
            self.on_colour, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.phase = None
        self.colours = {}
        self.t0 = time.monotonic()
        self.table_dirty = False
        self.writer = self.file = None
        folder = os.path.expanduser(p('csv_dir', '~/.ros/target_log').value)
        if folder:
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, time.strftime('targets_%Y%m%d_%H%M%S.csv'))
            self.file = open(path, 'w', newline='')
            self.writer = csv.writer(self.file)
            self.writer.writerow(CSV_HEADER)
            self.get_logger().info('Writing target log to %s' % path)
        self.gazebo = None
        if p('gazebo_markers', False).value:
            origin = [float(v) for v in p('gazebo_map_origin', [0.0, 0.0, 0.0]).value]
            if len(origin) != 3:
                raise ValueError('gazebo_map_origin must be [x, y, yaw]')
            self.gazebo = GazeboMarkers(self.get_logger(),
                                        p('gazebo_marker_service', '/marker_array').value,
                                        tuple(origin),
                                        float(p('gazebo_marker_lifetime_sec', 3.0).value))
        table_period = float(p('table_period_sec', 10.0).value)  # 0 disables
        if table_period > 0:
            self.create_timer(table_period, self.print_table)
        self.create_timer(float(p('marker_period_sec', 1.0).value), self.publish_markers)

    # ----- helpers ---------------------------------------------------------------------

    def now(self):
        """Seconds since the node started (monotonic clock)."""
        return time.monotonic() - self.t0

    def robot(self):
        """Robot pose (x, y, yaw) in the map frame from TF, or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time())
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def colour(self, entry):
        """Display colour: the measured colour name, else a stable placeholder colour."""
        if entry.colour_name in NAMED_RGB:
            return NAMED_RGB[entry.colour_name]
        key = entry.color if entry.kind == 'bin' else entry.object_id
        if key not in self.colours:
            self.colours[key] = palette(len(self.colours))
        return self.colours[key]

    @staticmethod
    def alpha(entry, value=1.0):
        """Faded for blocks that are finished (completed or given up)."""
        return 0.3 * value if entry.status in ('completed', 'given_up') else value

    def write(self, event, entry):
        """Append one CSV row."""
        if self.writer is not None:
            self.writer.writerow(self.log.csv_row(self.now(), event, entry, self.robot(),
                                                  self.phase))
            self.file.flush()

    # ----- callbacks -------------------------------------------------------------------

    def on_target(self, msg):
        """A block or bin accepted by the scheduler: update the table and the CSV."""
        if msg.object_pose.header.frame_id not in ('', self.frame):
            self.get_logger().warning('Ignoring %s: pose in %s, expected %s'
                                      % (msg.object_id, msg.object_pose.header.frame_id,
                                         self.frame))
            return
        o, a = msg.object_pose.pose, msg.approach_pose.pose
        event, entry = self.log.update(
            self.now(), msg.object_id, msg.color, msg.shape,
            (o.position.x, o.position.y),
            (a.position.x, a.position.y, yaw_of(a.orientation)))
        if event == 'new':
            self.get_logger().info(
                'New %s %s: object_pose (%.2f, %.2f), approach_pose (%.2f, %.2f, %.0f deg)'
                % (entry.kind, entry.object_id, entry.obj[0], entry.obj[1],
                   entry.approach[0], entry.approach[1], math.degrees(entry.approach[2])))
            self.warn_mismatch(entry)
        if event != 'same' or self.log_unchanged:
            self.write(event, entry)
        self.table_dirty = True

    def on_status(self, msg):
        """Scheduler status (JSON): mission phase and block states."""
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        state = s.get('state')
        self.phase = PHASES.get(state, (state or '').lower()) or None
        for entry in self.log.set_status(s):
            self.write('status', entry)
            self.table_dirty = True

    def on_colour(self, msg):
        """Measured colour name of a target (JSON from the perception bridge)."""
        try:
            c = json.loads(msg.data)
            object_id, name = c['object_id'], str(c['colour'])
        except (ValueError, KeyError, TypeError):
            return
        entry = self.log.set_colour(object_id, name)
        if entry is not None:
            self.write('colour', entry)
            self.table_dirty = True
            self.warn_mismatch(entry)

    def warn_mismatch(self, entry):
        """Warn if this block or bin is now part of a pair with different colour names."""
        for block, bin_, verdict in self.log.pairs():
            if verdict == 'MISMATCH' and entry in (block, bin_):
                self.get_logger().warning(
                    'Colour MISMATCH: %s %s block is matched to %s %s bin'
                    % (block.object_id, block.colour_name, bin_.object_id, bin_.colour_name))

    def print_table(self):
        """Timer: log the table when something changed since the last print."""
        if self.table_dirty:
            self.table_dirty = False
            self.get_logger().info('\n' + self.log.table(self.now(), self.robot(), self.phase))

    # ----- markers ---------------------------------------------------------------------

    def marker(self, mid, mtype, rgb, alpha=1.0):
        """Empty RViz marker in the map frame."""
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'targets', mid, mtype, Marker.ADD
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], alpha
        m.pose.orientation.w = 1.0
        return m

    def current_goal(self):
        """approach_pose the robot is driving to now: the active block's, or its bin's.

        going_to_block / picking -> the active block's approach_pose;
        carrying_to_bin / placing -> the approach_pose of that block's bin.
        None in every other phase (exploring, looking for a bin, finished, ...).
        """
        active = next((e for e in self.log.entries.values() if e.status == 'active'), None)
        if active is None:
            return None
        if self.phase in ('going_to_block', 'picking'):
            return active
        if self.phase in ('carrying_to_bin', 'placing'):
            return self.log.bin_for(active)
        return None

    @staticmethod
    def text_rgb(rgb):
        """A lighter version of a colour, easier to read as text on the dark background."""
        return tuple(0.45 + 0.55 * c for c in rgb)

    def add_pair_markers(self, arr):
        """Dashed line block -> its bin, and a block -> bin summary below the bins."""
        lines = []   # (text, rgb): one text marker per line, each in its block's colour
        for i, (block, bin_, verdict) in enumerate(self.log.pairs()):
            name = (block.colour_name or '?').upper()
            if bin_ is None:
                lines.append(('%s block -> bin not matched yet' % name, self.colour(block)))
                continue
            bad = verdict == 'MISMATCH'
            lines.append(('%s block -> %s bin  %s' % (
                name, (bin_.colour_name or '?').upper(),
                {'ok': 'OK', 'MISMATCH': 'MISMATCH'}.get(verdict, '?')),
                (1.0, 0.0, 1.0) if bad else self.colour(block)))
            m = self.marker(8000 + i, Marker.LINE_LIST,
                            (1.0, 0.0, 1.0) if bad else self.colour(block),
                            1.0 if bad else self.alpha(block, 0.7))
            m.scale.x = 0.05 if bad else 0.02
            (x0, y0), (x1, y1) = block.obj, bin_.obj
            n = 24   # dashes
            for k in range(0, n, 2):
                m.points += [Point(x=x0 + (x1 - x0) * k / n, y=y0 + (y1 - y0) * k / n, z=0.04),
                             Point(x=x0 + (x1 - x0) * (k + 1) / n,
                                   y=y0 + (y1 - y0) * (k + 1) / n, z=0.04)]
            arr.markers.append(m)
        bins = [e for e in self.log.entries.values() if e.kind == 'bin']
        if not bins:
            return
        x = sum(b.obj[0] for b in bins) / len(bins) + self.summary_offset[0]
        y = min(b.obj[1] for b in bins) + self.summary_offset[1]
        if not lines:
            lines = [('no blocks yet', (1.0, 1.0, 1.0))]
        for k, (text, rgb) in enumerate([('Block -> bin', (1.0, 1.0, 1.0))] + lines):
            m = self.marker(9001 + k, Marker.TEXT_VIEW_FACING, self.text_rgb(rgb))
            m.scale.z = self.text_size
            m.pose.position.x = x
            m.pose.position.y = y - 1.3 * self.text_size * (k + 1)
            m.pose.position.z = 0.6
            m.text = text
            arr.markers.append(m)

    def publish_markers(self):
        """Timer: draw every target in RViz (and Gazebo if enabled)."""
        clear = Marker()
        clear.header.frame_id = self.frame
        clear.action = Marker.DELETEALL
        arr = MarkerArray(markers=[clear])
        items = []
        robot = self.robot()
        for i, e in enumerate(self.log.entries.values()):
            rgb = self.colour(e)
            items.append((e, rgb))
            base = i * 10
            ox, oy = e.obj
            ax, ay, ayaw = e.approach
            if e.kind == 'block':
                m = self.marker(base, Marker.CUBE, rgb, self.alpha(e))
                m.scale.x = m.scale.y = m.scale.z = 0.12 if e.status == 'active' else 0.08
                m.pose.position.x, m.pose.position.y, m.pose.position.z = ox, oy, 0.06
            else:
                m = self.marker(base, Marker.CYLINDER, rgb, 0.6)
                m.scale.x = m.scale.y = 0.30
                m.scale.z = 0.04
                m.pose.position.x, m.pose.position.y, m.pose.position.z = ox, oy, 0.02
            arr.markers.append(m)
            m = self.marker(base + 1, Marker.ARROW, rgb, self.alpha(e, 0.9))
            m.scale.x, m.scale.y, m.scale.z = 0.30, 0.05, 0.05
            m.pose.position.x, m.pose.position.y, m.pose.position.z = ax, ay, 0.03
            m.pose.orientation.z, m.pose.orientation.w = math.sin(ayaw / 2), math.cos(ayaw / 2)
            arr.markers.append(m)
            m = self.marker(base + 2, Marker.LINE_LIST, rgb, self.alpha(e, 0.6))
            m.scale.x = 0.015
            m.points = [Point(x=ax, y=ay, z=0.03), Point(x=ox, y=oy, z=0.03)]
            arr.markers.append(m)
            if len(e.history) > 1:
                m = self.marker(base + 3, Marker.SPHERE_LIST, rgb, 0.5)
                m.scale.x = m.scale.y = m.scale.z = 0.03
                m.points = [Point(x=x, y=y, z=0.02) for x, y in e.history[:-1]]
                arr.markers.append(m)
            # Label in the object's colour: blocks above the object, bins below it, so
            # that labels of neighbouring objects and of the mock world do not overlap.
            m = self.marker(base + 4, Marker.TEXT_VIEW_FACING, self.text_rgb(rgb),
                            self.alpha(e))
            m.scale.z = self.text_size
            colour = (e.colour_name or '?').upper()
            if e.kind == 'bin':
                m.text = '%s bin' % colour
                m.pose.position.x, m.pose.position.y = ox, oy - 0.2 - self.text_size
            else:
                m.text = '%s block\n%s' % (colour, e.status)
                m.pose.position.x, m.pose.position.y = ox, oy + 0.2 + 1.5 * self.text_size
            m.pose.position.z = 0.6
            arr.markers.append(m)
        self.add_pair_markers(arr)
        goal = self.current_goal()
        if goal is not None and robot is not None:
            # White line: robot -> the approach_pose it is driving to right now.
            gx, gy, _ = goal.approach
            m = self.marker(9000, Marker.LINE_STRIP, (1.0, 1.0, 1.0), 0.9)
            m.scale.x = 0.03
            m.points = [Point(x=robot[0], y=robot[1], z=0.05), Point(x=gx, y=gy, z=0.05)]
            arr.markers.append(m)
        self.marker_pub.publish(arr)
        if self.gazebo is not None:
            self.gazebo.send(items)

    def destroy_node(self):
        """Print the final table and close the CSV file."""
        if self.log.entries:
            self.get_logger().info('\n' + self.log.table(self.now(), self.robot(), self.phase))
        if self.file is not None:
            self.file.close()
        super().destroy_node()


def main(args=None):
    """Entry point: spin the target visualiser node."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = TargetViz()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
