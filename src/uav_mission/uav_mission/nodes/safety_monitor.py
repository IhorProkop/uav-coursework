import math
import time
from typing import Optional

from ardupilot_msgs.msg import Status
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..core.safety_assessment import SafetyLevel, SafetyThresholds, ScanSample, assess_safety
from ..core.watchdog import WatchdogGroup
from ..ros_support.messages import LATCHED, RELIABLE, json_message, parse_json
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import NUMBER, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource

PARAMETERS = {
    "frames.map": TEXT,
    "frames.body": TEXT,
    "topics.scan": TEXT,
    "topics.odometry": TEXT,
    "topics.map": TEXT,
    "topics.autopilot_status": TEXT,
    "topics.velocity_command": TEXT,
    "topics.mission_state": TEXT,
    "topics.safety_status": TEXT,
    "topics.mission_events": TEXT,
    "safety.stop_distance": NUMBER,
    "safety.critical_distance": NUMBER,
    "safety.sector_half_width_deg": NUMBER,
    "safety.moving_speed": NUMBER,
    "safety.publish_period": NUMBER,
    "safety.command_timeout": NUMBER,
    "timeouts.odometry": NUMBER,
    "timeouts.scan": NUMBER,
    "timeouts.map": NUMBER,
    "timeouts.tf": NUMBER,
    "timeouts.autopilot_status": NUMBER,
}

TERMINAL = ("finished", "failed")


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__("safety_monitor")
        p = load_parameters(self, PARAMETERS)
        self._p = p
        self._thresholds = SafetyThresholds(
            stop_distance=p["safety.stop_distance"],
            critical_distance=p["safety.critical_distance"],
            sector_half_width=math.radians(p["safety.sector_half_width_deg"]),
            moving_speed=p["safety.moving_speed"],
        )
        self._watchdogs = WatchdogGroup(time.monotonic)
        for name, key in (
            ("odometry", "timeouts.odometry"),
            ("scan", "timeouts.scan"),
            ("map", "timeouts.map"),
            ("tf map->base_link", "timeouts.tf"),
            ("autopilot status", "timeouts.autopilot_status"),
        ):
            self._watchdogs.add(name, p[key])
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._scan: Optional[ScanSample] = None
        self._command = (0.0, 0.0)
        self._command_at = 0.0
        self._previous_level = SafetyLevel.OK
        self._publisher = self.create_publisher(String, p["topics.safety_status"], RELIABLE)
        self._event_publisher = self.create_publisher(String, p["topics.mission_events"], RELIABLE)
        self.create_subscription(
            LaserScan, p["topics.scan"], self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, p["topics.odometry"], self._feed("odometry"), qos_profile_sensor_data
        )
        self.create_subscription(OccupancyGrid, p["topics.map"], self._feed("map"), LATCHED)
        self.create_subscription(
            Status, p["topics.autopilot_status"], self._feed("autopilot status"), 10
        )
        self.create_subscription(TwistStamped, p["topics.velocity_command"], self._on_command, 10)
        self.create_subscription(String, p["topics.mission_state"], self._on_state, LATCHED)
        self.create_timer(p["safety.publish_period"], self._tick)

    def _feed(self, name: str):
        def callback(_message) -> None:
            self._watchdogs.feed(name)

        return callback

    def _on_scan(self, message: LaserScan) -> None:
        self._watchdogs.feed("scan")
        self._scan = ScanSample(
            list(message.ranges),
            message.angle_min,
            message.angle_increment,
            message.range_min,
            message.range_max,
        )

    def _on_command(self, message: TwistStamped) -> None:
        self._command = (message.twist.linear.x, message.twist.linear.y)
        self._command_at = time.monotonic()

    def _on_state(self, message: String) -> None:
        payload = parse_json(message)
        if payload is not None and payload.get("state") in TERMINAL:
            raise NodeFinished()

    def _tick(self) -> None:
        planar = self._pose.planar()
        yaw = 0.0
        if planar is not None:
            message = self._pose.lookup()
            if message is not None and self._pose.age(message) <= self._p["timeouts.tf"]:
                self._watchdogs.feed("tf map->base_link")
            yaw = planar[2]
        command = self._command
        if time.monotonic() - self._command_at > self._p["safety.command_timeout"]:
            command = (0.0, 0.0)
        assessment = assess_safety(
            self._scan, command, yaw, self._watchdogs.expired(), self._thresholds
        )
        self._publisher.publish(
            json_message(
                {
                    "level": assessment.level.value,
                    "reasons": list(assessment.reasons),
                    "min_range": assessment.min_range,
                    "min_range_ahead": assessment.min_range_ahead,
                }
            )
        )
        if assessment.level is not self._previous_level:
            self._event_publisher.publish(
                json_message(
                    {
                        "source": "safety_monitor",
                        "event": "safety_level_changed",
                        "previous": self._previous_level.value,
                        "level": assessment.level.value,
                        "reasons": list(assessment.reasons),
                        "min_range": assessment.min_range,
                    }
                )
            )
            text = f"safety level {assessment.level.value}: {'; '.join(assessment.reasons)}"
            if assessment.level is SafetyLevel.OK:
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
            self._previous_level = assessment.level


def main(args=None) -> int:
    return run_node(SafetyMonitor, args)
