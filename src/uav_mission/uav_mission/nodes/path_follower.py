import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

from ..core.configuration import MotionParameters, build_follower_settings
from ..core.follower_control import FollowerController
from ..core.frames import RigidTransform, frame_alignment, quaternion_from_yaw
from ..core.velocity import altitude_hold_speed
from ..ros_support.messages import (
    LATCHED,
    RELIABLE,
    json_message,
    parse_json,
    path_points,
)
from ..ros_support.height_source import AutopilotPose
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import FLAG, NUMBER, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource

PARAMETERS = {
    "frames.map": TEXT,
    "frames.body": TEXT,
    "frames.autopilot_command": TEXT,
    "topics.planned_path": TEXT,
    "topics.mission_state": TEXT,
    "topics.safety_status": TEXT,
    "topics.velocity_command": TEXT,
    "topics.autopilot_pose": TEXT,
    "topics.follower_status": TEXT,
    "mission.waypoint_tolerance": NUMBER,
    "mission.flight_altitude": NUMBER,
    "motion.speed_limit": NUMBER,
    "motion.min_speed": NUMBER,
    "motion.approach_gain": NUMBER,
    "motion.corner_speed": NUMBER,
    "motion.corner_gain": NUMBER,
    "motion.max_acceleration": NUMBER,
    "motion.lookahead_distance": NUMBER,
    "motion.corner_lookahead_distance": NUMBER,
    "motion.search_window": NUMBER,
    "motion.control_period": NUMBER,
    "altitude.gain": NUMBER,
    "altitude.max_vertical_speed": NUMBER,
    "frame_alignment.enabled": FLAG,
    "timeouts.pose": NUMBER,
}

COMMANDING_STATES = frozenset(
    {"waiting_for_path", "following_path", "replanning", "holding_at_waypoint"}
)
TERMINAL = ("finished", "failed")


class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower")
        p = load_parameters(self, PARAMETERS)
        self._p = p
        self._controller = FollowerController(
            build_follower_settings(
                MotionParameters(
                    speed_limit=p["motion.speed_limit"],
                    min_speed=p["motion.min_speed"],
                    approach_gain=p["motion.approach_gain"],
                    corner_speed=p["motion.corner_speed"],
                    corner_gain=p["motion.corner_gain"],
                    max_acceleration=p["motion.max_acceleration"],
                    lookahead_distance=p["motion.lookahead_distance"],
                    corner_lookahead_distance=p["motion.corner_lookahead_distance"],
                    search_window=p["motion.search_window"],
                    waypoint_tolerance=p["mission.waypoint_tolerance"],
                )
            )
        )
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._mission_state = ""
        self._safety_level = "ok"
        self._autopilot = AutopilotPose(self, p["topics.autopilot_pose"])
        self._alignment = RigidTransform.identity()
        self._last_status = 0.0
        self._was_commanding = False
        self._command_publisher = self.create_publisher(
            TwistStamped, p["topics.velocity_command"], 10
        )
        self._status_publisher = self.create_publisher(
            String, p["topics.follower_status"], RELIABLE
        )
        self.create_subscription(Path, p["topics.planned_path"], self._on_path, LATCHED)
        self.create_subscription(String, p["topics.mission_state"], self._on_state, LATCHED)
        self.create_subscription(String, p["topics.safety_status"], self._on_safety, RELIABLE)
        self.create_timer(p["motion.control_period"], self._tick)

    def _on_path(self, message: Path) -> None:
        points = path_points(message)
        if len(points) < 2:
            self._controller.clear_path()
            return
        self._controller.set_path(points)

    def _on_state(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._mission_state = str(payload.get("state", ""))
        if self._mission_state in TERMINAL:
            raise NodeFinished()

    def _on_safety(self, message: String) -> None:
        payload = parse_json(message)
        if payload is not None:
            self._safety_level = str(payload.get("level", "critical"))

    def _update_alignment(self, map_yaw: float) -> None:
        autopilot_yaw = self._autopilot.yaw
        if not self._p["frame_alignment.enabled"] or autopilot_yaw is None:
            return
        body_in_autopilot = RigidTransform.from_pose(
            (0.0, 0.0, 0.0), quaternion_from_yaw(autopilot_yaw)
        )
        body_in_map = RigidTransform.from_pose((0.0, 0.0, 0.0), quaternion_from_yaw(map_yaw))
        self._alignment = frame_alignment(body_in_autopilot, body_in_map)

    def _publish_velocity(self, vx: float, vy: float, vz: float) -> None:
        x, y, z = self._alignment.rotate_vector((vx, vy, vz))
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._p["frames.autopilot_command"]
        message.twist.linear.x = x
        message.twist.linear.y = y
        message.twist.linear.z = z
        self._command_publisher.publish(message)

    def _vertical_speed(self) -> float:
        fresh = self._autopilot.age() <= self._p["timeouts.pose"]
        return altitude_hold_speed(
            self._autopilot.height if fresh else None,
            self._p["mission.flight_altitude"],
            self._p["altitude.gain"],
            self._p["altitude.max_vertical_speed"],
        )

    def _tick(self) -> None:
        commanding = self._mission_state in COMMANDING_STATES
        if not commanding:
            if self._was_commanding:
                self._controller.hold()
                self._publish_velocity(0.0, 0.0, 0.0)
                self._was_commanding = False
                self.get_logger().info(
                    f"velocity commands stopped in state '{self._mission_state}'"
                )
            return
        planar = self._pose.planar()
        if planar is None:
            self._controller.hold()
            return
        message = self._pose.lookup()
        if message is not None and self._pose.age(message) > self._p["timeouts.pose"]:
            self._controller.hold()
            self._publish_velocity(0.0, 0.0, 0.0)
            return
        self._was_commanding = True
        position, _, yaw = planar
        self._update_alignment(yaw)
        vertical = self._vertical_speed()
        moving = self._mission_state == "following_path" and self._safety_level == "ok"
        if not moving:
            self._controller.hold()
            self._publish_velocity(0.0, 0.0, vertical)
            self._report(position, None)
            return
        command = self._controller.step(position, self._p["motion.control_period"])
        self._publish_velocity(command.velocity[0], command.velocity[1], vertical)
        self._report(position, command)

    def _report(self, position, command) -> None:
        now = time.monotonic()
        if now - self._last_status < 0.5:
            return
        self._last_status = now
        payload = {
            "state": self._mission_state,
            "safety": self._safety_level,
            "position": position,
            "has_path": self._controller.has_path,
        }
        if command is not None:
            payload.update(
                {
                    "speed": command.speed,
                    "distance_to_goal": command.distance_to_goal,
                    "remaining_length": command.remaining_length,
                    "cross_track_error": command.cross_track_error,
                    "arrived": command.arrived,
                }
            )
        self._status_publisher.publish(json_message(payload))

    def on_shutdown(self) -> None:
        if self._was_commanding:
            self._publish_velocity(0.0, 0.0, 0.0)


def main(args=None) -> int:
    return run_node(PathFollower, args)
