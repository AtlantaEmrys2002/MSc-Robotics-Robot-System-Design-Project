"""Mock world node: lets the REAL scheduler and explorer run a whole mission without a robot.

MOCK ONLY. It replaces SLAM, TF, Nav2, the arm and perception with fakes built on
mock_world_model.World. It sends no motor commands. Never run it in the same ROS domain as
a real Leo Rover (its fake /navigate_to_pose and /manipulate_object would answer real
clients). Use e.g. `export ROS_DOMAIN_ID=77` in every terminal.

Provides:
  pub /map (nav_msgs/OccupancyGrid, transient local)   what the lidar has seen so far
  tf  map -> base_footprint                            fake robot pose
  act /navigate_to_pose                                 fake Nav2 (A* path around walls)
  pub ~/markers (MarkerArray)                           blocks, bins, robot outline, camera
                                                        field of view, for RViz
  act /manipulate_object                                fake arm (checks distance + colour)
  pub /perception/detections (DetectionArray: HSV colour, position relative to the robot,
                              shape type)   fake perception -> the real perception_bridge
  sub /system/shutdown                                  logs instead of switching off

Ported from the feature/unknown-arena-fsm branch (PR #1). Changes: publishes the team
Detection interface (processed by the real perception_bridge) instead of a JSON topic; the fake action servers no longer
use asyncio.sleep (not supported by the rclpy executor); lidar/camera use ray casting and
a forward field of view; block colours are red / green / blue (the team's choice) by
default, or random / fixed for robustness checks (block_colours).
"""
import colorsys
import math
import random
import threading
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from leo_task_interfaces.action import ManipulateObject
from leo_task_interfaces.msg import HSV, Detection, DetectionArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .mock_world_model import RGB_COLOURS, World


class MockWorld(Node):
    """ROS 2 node 'mock_world': fake SLAM, TF, Nav2, arm and perception for end-to-end tests.

    MOCK ONLY: never run it in the same ROS domain as the real robot.
    """
    def __init__(self):
        """Build the fake arena and create the publishers, action servers and timers."""
        super().__init__('mock_world')
        p = self.declare_parameter
        # block_colours: rgb (default) = red / green / blue, the colours the team chose;
        # random = a new random set each run (nothing may depend on particular colours);
        # fixed = the old orange / purple / yellow set.
        mode = p('block_colours', 'rgb').value
        seed, colours = None, None
        if mode == 'rgb':
            colours = RGB_COLOURS
        elif mode != 'fixed':
            seed = int(p('colour_seed', -1).value)
            if seed < 0:
                seed = int(time.time()) % 100000
        self.world = World(layout=p('layout', 'square').value,   # square | l_shape | irregular
                           lidar_range=float(p('lidar_range_m', 12.0).value),
                           camera_range=float(p('camera_range_m', 2.5).value),
                           camera_fov_deg=float(p('camera_fov_deg', 80.0).value),
                           colour_seed=seed, colours=colours)
        self.base_frame = p('base_frame', 'base_footprint').value
        # Fake arm: reach is measured from the arm base, arm_base_x_m ahead of the robot
        # centre (keep it equal to perception_bridge's arm_base_x_m).
        self.arm_x = float(p('arm_base_x_m', 0.30).value)
        self.arm_reach = float(p('arm_reach_m', 0.45).value)
        self.speed = float(p('nav_speed_mps', 0.5).value)
        self.turn_rate = float(p('nav_turn_rate_rps', 1.5).value)
        # Test knob: false = bins are only reported while the robot stands still, so they
        # are not seen on the way back and the look-around at the start area is exercised.
        # Can be changed at run time with `ros2 param set`.
        p('report_bins_while_moving', True)
        self.moving_handle = None   # goal currently driving the robot
        self.lock = threading.Lock()
        self.current_nav = None
        self.last_tf_stamp = None
        self.logged_seen = set()
        group = ReentrantCallbackGroup()

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.tf_pub = TransformBroadcaster(self)
        self.det_pub = self.create_publisher(DetectionArray, '/perception/detections', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)  # like Nav2's planner_server
        ActionServer(self, NavigateToPose, '/navigate_to_pose', self.nav_execute,
                     goal_callback=self.accept_nav, cancel_callback=self.accept_cancel,
                     handle_accepted_callback=self.nav_accepted, callback_group=group)
        ActionServer(self, ManipulateObject, '/manipulate_object', self.arm_execute,
                     goal_callback=lambda _: GoalResponse.ACCEPT,
                     cancel_callback=self.accept_cancel, callback_group=group)
        self.create_subscription(Empty, '/system/shutdown', self.on_shutdown, 1)
        self.create_timer(1.0, self.publish_map, callback_group=group)
        self.create_timer(0.1, self.publish_tf, callback_group=group)
        self.create_timer(0.2, self.perceive, callback_group=group)
        self.create_timer(0.2, self.publish_markers, callback_group=group)
        self.get_logger().info('MOCK colours (seed %s; the robot does not know them): %s'
                               % (seed, self.world.colour_summary()))
        self.get_logger().warning('MOCK WORLD: fake SLAM, Nav2, arm and perception only')

    # ----- fake SLAM / TF --------------------------------------------------------------

    def stamp(self):
        """Current ROS time as a message stamp."""
        return self.get_clock().now().to_msg()

    def publish_map(self):
        # Only what the lidar has seen so far; the map grows like slam_toolbox's.
        """Publish the part of the map the fake lidar has seen (like slam_toolbox)."""
        with self.lock:
            ox, oy, width, height, data = self.world.slam_map()
            w = self.world
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.stamp()
        msg.info.resolution = w.resolution
        msg.info.width, msg.info.height = width, height
        msg.info.origin.position.x, msg.info.origin.position.y = ox, oy
        msg.info.origin.orientation.w = 1.0
        msg.data = data
        self.map_pub.publish(msg)

    def publish_tf(self):
        """Publish the fake map -> base_footprint transform."""
        with self.lock:
            x, y, yaw = self.world.robot
        t = TransformStamped()
        t.header.frame_id = 'map'
        t.header.stamp = self.stamp()
        t.child_frame_id = self.base_frame
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_pub.sendTransform(t)
        self.last_tf_stamp = t.header.stamp  # only after it was sent

    # ----- fake perception (what Millicent's module would publish) ----------------------

    def perceive(self):
        """Publish raw detections in the robot frame, like a camera module would."""
        hide_bins = self.moving_handle is not None and \
            not self.get_parameter('report_bins_while_moving').value
        with self.lock:
            rx, ry, ryaw = self.world.robot
            visible = [v for v in self.world.visible()
                       if not (hide_bins and v[0].kind == 'bin')]
            seen = [(t.hsv, t.shape, x, y) for t, x, y in visible]
            stamp = self.last_tf_stamp
        for t, _, _ in visible:
            if t.ident not in self.logged_seen:
                self.logged_seen.add(t.ident)
                self.get_logger().info('camera sees %s (%s) for the first time'
                                       % (t.ident, t.shape))
        if stamp is None:
            return
        msg = DetectionArray()
        msg.header.frame_id = self.base_frame
        msg.header.stamp = stamp  # same time as a published TF, so the bridge can look it up
        c, s = math.cos(-ryaw), math.sin(-ryaw)
        for (h, sat, val), shape, x, y in seen:
            det = Detection()  # Millicent's format: {color: {h,s,v}, position, type}
            det.color = HSV(h=float(h) + random.uniform(-2.0, 2.0), s=float(sat), v=float(val))
            det.type = shape
            dx, dy = x - rx, y - ry
            det.position = Point(x=dx * c - dy * s, y=dx * s + dy * c, z=0.0)
            msg.detections.append(det)
        self.det_pub.publish(msg)

    # ----- fake Nav2 -------------------------------------------------------------------

    def accept_nav(self, request):
        """Accept every navigation goal."""
        return GoalResponse.ACCEPT

    def accept_cancel(self, handle):
        """Accept every cancellation request."""
        return CancelResponse.ACCEPT

    def nav_accepted(self, handle):
        """Make the newest navigation goal the current one (preempting older goals) and run it."""
        with self.lock:
            self.current_nav = handle  # the newest goal preempts older ones, like Nav2
        handle.execute()

    def nav_execute(self, handle):
        """Drive smoothly to the goal along a path around walls so it can be watched in RViz.

        Still a fake: A* on the true map (not the SLAM map), no controller or collisions.
        """
        target = handle.request.pose.pose
        x, y = target.position.x, target.position.y
        yaw = 2.0 * math.atan2(target.orientation.z, target.orientation.w)
        with self.lock:
            ok = self.world.reachable(x, y)
            path = self.world.find_path(x, y) if ok else None
            rx, ry, ryaw = self.world.robot
        if path is None:
            self.get_logger().warning('fake Nav2: goal (%.2f, %.2f) %s'
                                      % (x, y, 'blocked' if not ok else 'has no path'))
            time.sleep(0.3)
            handle.abort()
            result = NavigateToPose.Result()
            # Like Nav2, a failed goal carries an error code (explore_lite blacklists
            # aborted goals only if the code is not 0; 0 means "preempted").
            if hasattr(result, 'error_code'):
                result.error_code = 9000
            if hasattr(result, 'error_msg'):
                result.error_msg = 'mock: goal blocked or no path'
            return result
        dt = 0.1
        self.publish_plan(rx, ry, path, yaw)
        poses = self.plan_motion(rx, ry, ryaw, path, yaw, dt)
        self.moving_handle = handle
        try:
            for k, (px, py, pyaw) in enumerate(poses):
                if handle.is_cancel_requested:
                    handle.canceled()
                    return NavigateToPose.Result()
                with self.lock:
                    preempted = self.current_nav is not handle
                    if not preempted:
                        self.world.set_pose(px, py, pyaw, reveal=(k % 5 == 0))
                if preempted:
                    handle.abort()
                    return NavigateToPose.Result()
                time.sleep(dt)
        finally:
            if self.moving_handle is handle:
                self.moving_handle = None
        with self.lock:
            self.world.set_pose(x, y, yaw)
        handle.succeed()
        return NavigateToPose.Result()

    def publish_plan(self, rx, ry, waypoints, yaw):
        """Global plan as Nav2 publishes it on /plan; the last pose carries the goal yaw."""
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.stamp()
        for k, (px, py) in enumerate([(rx, ry)] + list(waypoints)):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(px), float(py)
            a = yaw if k == len(waypoints) else 0.0
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(a / 2.0), math.cos(a / 2.0)
            msg.poses.append(ps)
        self.plan_pub.publish(msg)

    def plan_motion(self, rx, ry, ryaw, waypoints, yaw, dt):
        """Poses every dt seconds: for each waypoint turn towards it and drive straight,
        then turn to the goal yaw."""
        def wrap(a):
            return (a + math.pi) % (2 * math.pi) - math.pi

        def steps(amount, rate):
            return max(1, int(abs(amount) / (rate * dt)))

        poses = []
        cx, cy, heading = rx, ry, ryaw
        for wx, wy in waypoints:
            dist = math.hypot(wx - cx, wy - cy)
            if dist < 0.05:
                cx, cy = wx, wy
                continue
            new_heading = math.atan2(wy - cy, wx - cx)
            turn = wrap(new_heading - heading)
            n = steps(turn, self.turn_rate)
            poses += [(cx, cy, heading + turn * k / n) for k in range(1, n + 1)]
            heading = heading + turn
            n = steps(dist, self.speed)
            poses += [(cx + (wx - cx) * k / n, cy + (wy - cy) * k / n, heading)
                      for k in range(1, n + 1)]
            cx, cy = wx, wy
        turn = wrap(yaw - heading)
        n = steps(turn, self.turn_rate)
        poses += [(cx, cy, heading + turn * k / n) for k in range(1, n + 1)]
        return poses

    # ----- RViz markers ----------------------------------------------------------------

    def marker(self, mid, mtype, frame='map'):
        """Create an RViz marker with the given ID and type."""
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.stamp()
        m.ns, m.id, m.type, m.action = 'mock_world', mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def publish_markers(self):
        """Publish blocks, bins, the robot outline and the camera field of view for RViz."""
        with self.lock:
            things = [(t.kind, t.shape, t.hsv, t.x, t.y, t.held, t.delivered)
                      for t in self.world.things]
            rx, ry, ryaw = self.world.robot
        arr = MarkerArray()
        shapes = {'Sphere': Marker.SPHERE, 'Pyramid': Marker.CYLINDER}
        for i, (kind, shape, hsv, x, y, held, delivered) in enumerate(things):
            r, g, b = colorsys.hsv_to_rgb(hsv[0] / 180.0, hsv[1] / 255.0, hsv[2] / 255.0)
            if kind == 'bin':
                m = self.marker(i, Marker.CUBE)
                m.scale.x = m.scale.y = 0.3
                m.scale.z = 0.25
                m.color.a = 0.5
            else:
                m = self.marker(i, shapes.get(shape, Marker.CUBE))
                m.scale.x = m.scale.y = m.scale.z = 0.08
                m.color.a = 1.0
                if held:  # carried: show it on the robot
                    x, y = rx + 0.25 * math.cos(ryaw), ry + 0.25 * math.sin(ryaw)
            m.pose.position.x, m.pose.position.y = x, y
            m.pose.position.z = m.scale.z / 2
            m.color.r, m.color.g, m.color.b = r, g, b
            arr.markers.append(m)
            if kind == 'block':
                # Ground-truth label: small, grey and below the block, so that it does
                # not cover target_viz's coloured label above the block.
                label = self.marker(100 + i, Marker.TEXT_VIEW_FACING)
                label.pose.position.x, label.pose.position.y = x, y - 0.25
                label.pose.position.z = 0.1
                label.scale.z = 0.14
                label.color.r = label.color.g = label.color.b = 0.7
                label.color.a = 0.9
                label.text = 'delivered' if delivered else ('carried' if held else shape)
                arr.markers.append(label)
        # Robot footprint (425 x 448 mm) and camera field of view, in the robot frame.
        foot = self.marker(200, Marker.LINE_STRIP, self.base_frame)
        foot.scale.x = 0.02
        foot.color.g, foot.color.b, foot.color.a = 0.8, 1.0, 1.0
        hl, hw = 0.2125, 0.224
        foot.points = [Point(x=px, y=py, z=0.05) for px, py in
                       ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw))]
        arr.markers.append(foot)
        fov = self.marker(201, Marker.LINE_STRIP, self.base_frame)
        fov.scale.x = 0.015
        fov.color.r, fov.color.g, fov.color.a = 1.0, 0.9, 0.8
        half = math.radians(self.world.camera_fov_deg) / 2
        rng = self.world.camera_range
        fov.points = [Point(x=0.0, y=0.0, z=0.05),
                      Point(x=rng * math.cos(half), y=rng * math.sin(half), z=0.05),
                      Point(x=rng * math.cos(-half), y=rng * math.sin(-half), z=0.05),
                      Point(x=0.0, y=0.0, z=0.05)]
        arr.markers.append(fov)
        self.marker_pub.publish(arr)

    # ----- fake arm --------------------------------------------------------------------

    def arm_execute(self, handle):
        """Fake ManipulateObject server: pick or place in the fake world and report the payload state."""
        result = ManipulateObject.Result()
        for _ in range(10):
            if handle.is_cancel_requested:
                handle.canceled()
                result.holding_known = False
                return result
            time.sleep(0.1)
        req = handle.request
        with self.lock:
            if req.operation == 'pick':
                ok, message = self.world.pick(self.arm_reach, self.arm_x)
            elif req.operation == 'place':
                ok, message = self.world.place(self.arm_reach, self.arm_x)
            else:
                ok, message = False, 'unknown operation'
            holding = self.world.holding()
        result.success, result.holding_known, result.holding_object = ok, True, holding
        result.message = message
        self.get_logger().info('fake arm: %s %s -> %s' % (req.operation,
                                                          req.target.object_id, message))
        if ok:
            handle.succeed()
        else:
            handle.abort()
        return result

    def on_shutdown(self, _msg):
        """Log the shutdown request instead of switching anything off."""
        self.get_logger().warning('MOCK: the real robot would shut down now (RQ4.4.2)')


def main(args=None):
    """Entry point: spin the mock world on a multi-threaded executor."""
    rclpy.init(args=args)
    node = MockWorld()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
