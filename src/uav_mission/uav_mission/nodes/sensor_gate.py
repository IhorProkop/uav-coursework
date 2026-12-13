from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

from ..core.mission_trigger import MissionTrigger
from ..ros_support.messages import LATCHED, RELIABLE, json_message, parse_json
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import FLAG, INTEGER, NUMBER, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource

PARAMETERS = {
    "frames.map": TEXT,
    "frames.body": TEXT,
    "topics.mission_state": TEXT,
    "topics.mission_events": TEXT,
    "gate.enabled": FLAG,
    "gate.input_topic": TEXT,
    "gate.output_topic": TEXT,
    "gate.message_type": TEXT,
    "gate.trigger": TEXT,
    "gate.trigger_leg": INTEGER,
    "gate.trigger_distance": NUMBER,
}

TERMINAL = ("finished", "failed")


class SensorGate(Node):
    def __init__(self):
        super().__init__("sensor_gate")
        p = load_parameters(self, PARAMETERS)
        self._p = p
        if not p["gate.enabled"]:
            raise NodeFinished()
        self._trigger = MissionTrigger(
            p["gate.trigger"], p["gate.trigger_leg"], p["gate.trigger_distance"]
        )
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._state = ""
        self._leg = None
        self._closed = False
        self._relayed = 0
        self._dropped = 0
        message_type = get_message(p["gate.message_type"])
        self._output = self.create_publisher(
            message_type, p["gate.output_topic"], qos_profile_sensor_data
        )
        self._event_publisher = self.create_publisher(String, p["topics.mission_events"], RELIABLE)
        self.create_subscription(
            message_type,
            p["gate.input_topic"],
            self._on_message,
            qos_profile_sensor_data,
            raw=True,
        )
        self.create_subscription(String, p["topics.mission_state"], self._on_state, LATCHED)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f"relaying {p['gate.input_topic']} -> {p['gate.output_topic']} until trigger "
            f"{p['gate.trigger']} (leg {p['gate.trigger_leg']}, {p['gate.trigger_distance']} m)"
        )

    def _on_message(self, serialized: bytes) -> None:
        if self._closed:
            self._dropped += 1
            return
        self._relayed += 1
        self._output.publish(serialized)

    def _on_state(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._state = str(payload.get("state", ""))
        self._leg = payload.get("leg")
        if self._state in TERMINAL:
            self.get_logger().info(f"{self._dropped} messages withheld after the gate closed")
            raise NodeFinished()

    def _tick(self) -> None:
        if self._closed:
            return
        planar = self._pose.planar()
        position = None if planar is None else planar[0]
        if not self._trigger.update(self._state, self._leg, position):
            return
        self._closed = True
        self._event_publisher.publish(
            json_message(
                {
                    "source": "sensor_gate",
                    "event": "sensor_gate_closed",
                    "input_topic": self._p["gate.input_topic"],
                    "output_topic": self._p["gate.output_topic"],
                    "relayed_messages": self._relayed,
                    "mission_state": self._state,
                    "leg": self._leg,
                    "drone_map": position,
                }
            )
        )
        self.get_logger().warn(f"{self._p['gate.output_topic']} is no longer published")


def main(args=None) -> int:
    return run_node(SensorGate, args)
