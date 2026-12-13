import json
from typing import Any, Dict, List, Optional, Sequence

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ..core.frames import RigidTransform, yaw_from_quaternion
from ..core.geometry import Point
from ..core.grid_map import GridMap
from ..core.run_report import json_ready

LATCHED = QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
)
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


def json_message(payload: Dict[str, Any]) -> String:
    return String(data=json.dumps(json_ready(payload), ensure_ascii=False))


def parse_json(message: String) -> Optional[Dict[str, Any]]:
    try:
        payload = json.loads(message.data)
    except (TypeError, ValueError):
        return None
    return payload if isinstance(payload, dict) else None


def stamp_seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def stamp_key(stamp: Time) -> List[int]:
    return [int(stamp.sec), int(stamp.nanosec)]


def path_message(points: Sequence[Point], frame_id: str, stamp: Time) -> Path:
    message = Path()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    for x, y in points:
        pose = PoseStamped()
        pose.header = message.header
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


def path_points(message: Path) -> List[Point]:
    return [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]


def pose_message(point: Point, frame_id: str, stamp: Time, z: float = 0.0) -> PoseStamped:
    message = PoseStamped()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    message.pose.position.x = float(point[0])
    message.pose.position.y = float(point[1])
    message.pose.position.z = float(z)
    message.pose.orientation.w = 1.0
    return message


def grid_map_from_message(message: OccupancyGrid) -> GridMap:
    info = message.info
    return GridMap.from_flat(
        list(message.data),
        int(info.width),
        int(info.height),
        float(info.resolution),
        float(info.origin.position.x),
        float(info.origin.position.y),
    )


def quaternion_tuple(orientation) -> tuple:
    return orientation.x, orientation.y, orientation.z, orientation.w


def transform_from_message(message: TransformStamped) -> RigidTransform:
    translation = message.transform.translation
    return RigidTransform.from_pose(
        (translation.x, translation.y, translation.z),
        quaternion_tuple(message.transform.rotation),
    )


def planar_pose(message: TransformStamped) -> tuple:
    translation = message.transform.translation
    yaw = yaw_from_quaternion(quaternion_tuple(message.transform.rotation))
    return (translation.x, translation.y), translation.z, yaw
