"""ROS 2 node: print target and current position whenever the robot changes direction.

For the hardware team (tuning / training the drive). Works with any sender of Nav2 goals
(scheduler, explore_lite): the target is the last pose of the global plan Nav2 publishes.

Interfaces:
  tf   map -> base_footprint        current pose (sampled at `rate_hz`)
  sub  /plan                        nav_msgs/Path  (Nav2 planner_server; the mock publishes
                                    it too). Target = last pose of the path.
  sub  /task_scheduler/status       std_msgs/String (JSON): mission phase, carrying, block
  log  one line per event, e.g.
       TURN current (1.20, 0.40, 95 deg) -> target (3.00, 2.00, 45 deg) dist 2.41 m
            bearing -13 deg turned +32 deg
  csv  `~/.ros/nav_log/nav_<date>_<time>.csv` (`csv_dir`, empty = no file)

Events (turn_log.py): goal (new target), turn (heading changed by turn_threshold_deg
since the last event), stop (came to rest), state (mission phase changed). Each line
and CSV row also has the phase (exploring, going_to_block, picking, carrying_to_bin, ...),
whether a block is carried, and the block ID.
"""
import csv
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .turn_log import CSV_HEADER, TurnLog


def yaw_of(q):
    """Heading (rad) of a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavLogger(Node):
    """ROS 2 node 'nav_logger': logs direction changes with current and target pose.

    Used for drive tuning and as RQ1/RQ4 verification evidence; writes each event to the
    log and, if csv_dir is set, to a CSV file.
    """
    def __init__(self):
        """Declare parameters, open the CSV file and create subscriptions and the timer."""
        super().__init__('nav_logger')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.log = TurnLog(turn_threshold_deg=float(p('turn_threshold_deg', 30.0).value),
                           still_speed=float(p('still_speed', 0.02).value),
                           still_time=float(p('still_time_sec', 1.0).value))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Path, p('plan_topic', '/plan').value, self.on_plan, 10)
        self.create_subscription(String, p('status_topic', '/task_scheduler/status').value,
                                 self.on_status, 10)
        self.t0 = time.monotonic()
        self.writer = None
        self.file = None
        folder = os.path.expanduser(p('csv_dir', '~/.ros/nav_log').value)
        if folder:
            os.makedirs(folder, exist_ok=True)
            name = time.strftime('nav_%Y%m%d_%H%M%S.csv')
            self.file = open(os.path.join(folder, name), 'w', newline='')
            self.writer = csv.writer(self.file)
            self.writer.writerow(CSV_HEADER)
            self.get_logger().info('Writing direction-change log to %s'
                                   % os.path.join(folder, name))
        self.create_timer(1.0 / float(p('rate_hz', 10.0).value), self.tick)

    def now(self):
        """Seconds since the node started (monotonic clock)."""
        return time.monotonic() - self.t0

    def pose(self):
        """Robot pose (x, y, yaw) in the map frame from TF, or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base_frame, Time())
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def on_plan(self, msg):
        """New Nav2 global plan: its last pose becomes the navigation target."""
        if not msg.poses:
            return
        if msg.header.frame_id and msg.header.frame_id != self.frame:
            return
        last = msg.poses[-1].pose
        target = (last.position.x, last.position.y, yaw_of(last.orientation))
        self.emit(self.log.set_target(self.now(), target, self.pose()))

    def on_status(self, msg):
        """Scheduler status (JSON): update the mission phase, payload and active block."""
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        self.emit(self.log.set_status(self.now(), s.get('state'), s.get('holding_object'),
                                      s.get('active_object') or ''))

    def tick(self):
        """Timer callback: feed the current pose to TurnLog."""
        pose = self.pose()
        if pose is not None:
            self.emit(self.log.update(self.now(), *pose))

    def emit(self, events):
        """Log each event and append it to the CSV file."""
        for event in events:
            self.get_logger().info(event.text())
            if self.writer is not None:
                self.writer.writerow(event.csv_row())
                self.file.flush()

    def destroy_node(self):
        """Close the CSV file before destroying the node."""
        if self.file is not None:
            self.file.close()
        super().destroy_node()


def main(args=None):
    """Entry point: spin the navigation logger node."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = NavLogger()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
