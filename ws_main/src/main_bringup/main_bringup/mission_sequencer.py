import json
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

# Import custom Action interface from ws_main's leo_interfaces package
from leo_interfaces.action import DirectObject


class MissionSequencerNode(Node):

    def __init__(self) -> None:
        super().__init__("mission_sequencer")

        # Action server topic name (agreed contract with navigation team)
        self.declare_parameter("action_name", "/direct_object")
        action_name = self.get_parameter("action_name").get_parameter_value().string_value

        # Internal state
        self.is_busy = False
        self.completed_count = 0
        self.latest_objects = []

        # Subscribe to all detected objects from detected_obj_pose
        self.create_subscription(
            String, "/detected_objects_list", self.objects_callback, 10
        )

        # Action Client to send target goal (coordinates + colour) to navigation
        self._action_client = ActionClient(self, DirectObject, action_name)

        # Timer loop to evaluate detections every 1.0 second
        self.timer = self.create_timer(1.0, self.sequence_loop)
        self.get_logger().info(
            f"MissionSequencer ready! Rule: NEAREST OBJECT -> Action: {action_name}"
        )

    def objects_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.latest_objects = data.get("objects", [])
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Invalid JSON from /detected_objects_list: {e}")

    def select_nearest_object(self):
        """Selects the single closest object from all currently detected objects."""
        if not self.latest_objects:
            return None

        sorted_objs = sorted(
            self.latest_objects,
            key=lambda obj: obj.get("distance", obj.get("z", float("inf")))
        )
        return sorted_objs[0]

    def sequence_loop(self) -> None:
        # Wait until the current navigation/pick action finishes
        if self.is_busy:
            return

        target = self.select_nearest_object()
        if target is None:
            return

        if not self._action_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(
                "Waiting for Navigation Action Server (/direct_object) to come online...",
                throttle_duration_sec=5.0,            
            )
            return

        self.send_direct_goal(target)

    def send_direct_goal(self, target: dict) -> None:
        self.is_busy = True

        goal_msg = DirectObject.Goal()
        goal_msg.colour = str(target["colour"])
        goal_msg.x = float(target["x"])
        goal_msg.y = float(target["y"])
        goal_msg.z = float(target["z"])

        self.get_logger().info(
            f"[TASK #{self.completed_count + 1}] Dispatching Goal -> "
            f"Colour: {goal_msg.colour.upper()} | Dist: {target.get('distance', target['z'])}m | "
            f"Coords: ({goal_msg.x}, {goal_msg.y}, {goal_msg.z})m"
        )

        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal REJECTED by Navigation Server! Retrying next cycle...")
            self.is_busy = False
            return

        self.get_logger().info("Goal ACCEPTED by Navigation Server! Waiting for completion...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg) -> None:
        self.get_logger().info(f"Navigation Feedback: {feedback_msg.feedback.status}")

    def get_result_callback(self, future) -> None:
        result = future.result().result
        if result.success:
            self.completed_count += 1
            self.get_logger().info(
                f"[TASK #{self.completed_count}] COMPLETED: {result.message}"
            )
        else:
            self.get_logger().warn(f"Task FAILED: {result.message}. Retrying...")
        # Unlock sequencer to process the next nearest object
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