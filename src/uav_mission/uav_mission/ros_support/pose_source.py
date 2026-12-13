from typing import Optional, Tuple

from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.frames import RigidTransform
from ..core.geometry import Point
from .messages import planar_pose, transform_from_message


class PoseSource:
    def __init__(self, node: Node, map_frame: str, body_frame: str):
        self._node = node
        self._map_frame = map_frame
        self._body_frame = body_frame
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)
        self.last_error = ""

    @property
    def map_frame(self) -> str:
        return self._map_frame

    def lookup(self, child_frame: Optional[str] = None) -> Optional[TransformStamped]:
        try:
            return self._buffer.lookup_transform(
                self._map_frame, child_frame or self._body_frame, Time()
            )
        except TransformException as error:
            self.last_error = str(error)
            return None

    def transform(self, child_frame: str) -> Optional[RigidTransform]:
        message = self.lookup(child_frame)
        return None if message is None else transform_from_message(message)

    def planar(self) -> Optional[Tuple[Point, float, float]]:
        message = self.lookup()
        return None if message is None else planar_pose(message)

    def age(self, message: TransformStamped) -> float:
        now = self._node.get_clock().now()
        return (now - Time.from_msg(message.header.stamp)).nanoseconds * 1e-9

    def is_fresh(self, max_age: float) -> bool:
        message = self.lookup()
        return message is not None and self.age(message) <= max_age

    def can_transform(self, timeout: float = 0.0) -> bool:
        return self._buffer.can_transform(
            self._map_frame, self._body_frame, Time(), Duration(seconds=timeout)
        )
