import math
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

from leo_interfaces.action import DirectObject
from object_detection_interfaces.msg import Object, ObjectsDetectedStamped


class MissionSequencerNode(Node):

    def __init__(self) -> None:
        super().__init__("mission_sequencer")

        # Parameters
        self.declare_parameter("action_name", "/direct_object")
        self.declare_parameter("detection_topic", "/detected_objects")
        self.declare_parameter("target_type", "block")
        self.declare_parameter("target_colours", ["purple", "red", "green"])
        self.declare_parameter("detection_timeout_sec", 2.0)
        self.declare_parameter("auto_start", False)

        action_name = self.get_parameter("action_name").get_parameter_value().string_value
        detection_topic = self.get_parameter("detection_topic").get_parameter_value().string_value
        self.target_type = self.get_parameter("target_type").get_parameter_value().string_value.lower()
        self.target_colours = [
            c.lower() for c in self.get_parameter("target_colours").get_parameter_value().string_array_value
        ]
        self.detection_timeout_sec = (
            self.get_parameter("detection_timeout_sec").get_parameter_value().double_value
        )

        # Pure mission & safety state
        self.is_enabled = self.get_parameter("auto_start").get_parameter_value().bool_value
        self.is_estop = False
        self.is_busy = False
        self.completed_count = 0
        self.latest_objects: list[Object] = []
        self.last_detection_time = None
        self._active_goal_handle = None

        # Subscriptions
        self.create_subscription(ObjectsDetectedStamped, detection_topic, self.objects_callback, 10)
        self.create_subscription(Bool, "/mission/enable", self.enable_callback, 10)
        self.create_subscription(Bool, "/mission/estop", self.estop_callback, 10)

        # Action Client
        self._action_client = ActionClient(self, DirectObject, action_name)

        self.timer = self.create_timer(1.0, self.sequence_loop)
        mode_str = "AUTO-START" if self.is_enabled else "STANDBY (waiting for /mission/enable)"
        self.get_logger().info(f"MissionSequencer ready [{mode_str}] -> Action: {action_name}")

    def enable_callback(self, msg: Bool) -> None:
        if msg.data:
            if self.is_estop:
                self.get_logger().warn("START blocked: E-STOP is active. Reset E-STOP first.")
                return
            self.is_enabled = True
            self.get_logger().info("Mission STARTED.")
        else:
            self.is_enabled = False
            self.get_logger().info("Mission PAUSED.")

    def estop_callback(self, msg: Bool) -> None:
        if msg.data:
            self.is_estop = True
            self.is_enabled = False
            self.get_logger().error("EMERGENCY STOP TRIGGERED! Cancelling active goal.")
            if self._active_goal_handle is not None:
                self._active_goal_handle.cancel_goal_async()
                self._active_goal_handle = None
            self.is_busy = False
        else:
            self.is_estop = False
            self.get_logger().info("E-STOP cleared. System in STANDBY.")

    def objects_callback(self, msg: ObjectsDetectedStamped) -> None:
        self.latest_objects = list(msg.object_list.objects)
        self.last_detection_time = self.get_clock().now()

    def _is_detection_fresh(self) -> bool:
        if self.last_detection_time is None:
            return False
        age_sec = (self.get_clock().now() - self.last_detection_time).nanoseconds * 1e-9
        return age_sec <= self.detection_timeout_sec

    def _object_distance(self, obj: Object) -> float:
        pos = obj.pose.position
        return math.hypot(pos.x, pos.y, pos.z)

    def select_nearest_object(self) -> Object | None:
        if not self.latest_objects or not self._is_detection_fresh():
            return None

        candidates = [
            obj for obj in self.latest_objects
            if (not self.target_colours or obj.colour.strip().lower() in self.target_colours)
            and (not self.target_type or not obj.type.strip() or obj.type.strip().lower() == self.target_type)
        ]
        return min(candidates, key=self._object_distance) if candidates else None

    def sequence_loop(self) -> None:
        if self.is_estop or not self.is_enabled or self.is_busy:
            return

        target = self.select_nearest_object()
        if target is None:
            return

        if not self._action_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn(
                "Waiting for Action Server (/direct_object) to come online...",
                throttle_duration_sec=5.0,
            )
            return

        self.send_direct_goal(target)

    def send_direct_goal(self, target: Object) -> None:
        self.is_busy = True
        dist = self._object_distance(target)

        goal_msg = DirectObject.Goal()
        goal_msg.colour = str(target.colour)
        goal_msg.x = float(target.pose.position.x)
        goal_msg.y = float(target.pose.position.y)
        goal_msg.z = float(target.pose.position.z)

        self.get_logger().info(
            f"[TASK #{self.completed_count + 1}] Dispatching Goal -> "
            f"Colour: {goal_msg.colour.upper()} | Dist: {dist:.3f}m | "
            f"Coords: ({goal_msg.x:.3f}, {goal_msg.y:.3f}, {goal_msg.z:.3f})m"
        )

        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal REJECTED by Action Server!")
            self.is_busy = False
            return

        self._active_goal_handle = goal_handle
        self.get_logger().info("Goal ACCEPTED! Executing...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg) -> None:
        self.get_logger().info(f"Action Feedback: {feedback_msg.feedback.status}")

    def get_result_callback(self, future) -> None:
        self._active_goal_handle = None
        result = future.result().result
        if result.success:
            self.completed_count += 1
            self.get_logger().info(f"[TASK #{self.completed_count}] COMPLETED: {result.message}")
        else:
            self.get_logger().warn(f"Task FAILED: {result.message}")
        self.is_busy = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionSequencerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()