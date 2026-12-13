import time
from typing import Optional

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from ..core.frames import yaw_from_quaternion
from .messages import quaternion_tuple


class AutopilotPose:
    def __init__(self, node: Node, topic: str):
        self._message: Optional[PoseStamped] = None
        self._received_at: Optional[float] = None
        node.create_subscription(PoseStamped, topic, self._on_pose, qos_profile_sensor_data)

    def _on_pose(self, message: PoseStamped) -> None:
        self._message = message
        self._received_at = time.monotonic()

    def age(self) -> float:
        if self._received_at is None:
            return float("inf")
        return time.monotonic() - self._received_at

    @property
    def height(self) -> Optional[float]:
        if self._message is None:
            return None
        return self._message.pose.position.z

    @property
    def yaw(self) -> Optional[float]:
        if self._message is None:
            return None
        return yaw_from_quaternion(quaternion_tuple(self._message.pose.orientation))
