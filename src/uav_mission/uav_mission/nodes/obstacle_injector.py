import argparse
import subprocess
import sys
import time
from typing import List, Optional

from rclpy.node import Node
from std_msgs.msg import String

from ..core.mission_trigger import MissionTrigger
from ..core.obstacle_model import (
    BoxObstacle,
    obstacles_from_lists,
    placed_obstacle,
    service_succeeded,
    spawn_command,
)
from ..ros_support.messages import LATCHED, RELIABLE, json_message, parse_json
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import FLAG, INTEGER, NUMBER, NUMBERS, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource

PARAMETERS = {
    "frames.map": TEXT,
    "frames.body": TEXT,
    "frames.world": TEXT,
    "topics.mission_state": TEXT,
    "topics.mission_events": TEXT,
    "obstacles.enabled": FLAG,
    "obstacles.name_prefix": TEXT,
    "obstacles.x_world": NUMBERS,
    "obstacles.y_world": NUMBERS,
    "obstacles.size": NUMBERS,
    "obstacles.trigger": TEXT,
    "obstacles.trigger_leg": INTEGER,
    "obstacles.trigger_distance": NUMBER,
    "obstacles.placement": TEXT,
    "gazebo.world_name": TEXT,
    "gazebo.service_timeout_ms": INTEGER,
    "gazebo.retry_period": NUMBER,
}

TERMINAL = ("finished", "failed")


def spawn(world: str, obstacle: BoxObstacle, timeout_ms: int) -> bool:
    try:
        result = subprocess.run(
            spawn_command(world, obstacle, timeout_ms),
            capture_output=True,
            text=True,
            timeout=timeout_ms / 1000.0 + 5.0,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    return service_succeeded(result.stdout)


class ObstacleInjector(Node):
    def __init__(self):
        super().__init__("obstacle_injector")
        p = load_parameters(self, PARAMETERS)
        self._p = p
        self._pending: List[BoxObstacle] = []
        if p["obstacles.enabled"]:
            self._pending = obstacles_from_lists(
                p["obstacles.name_prefix"],
                p["obstacles.x_world"],
                p["obstacles.y_world"],
                p["obstacles.size"],
            )
        self._trigger = MissionTrigger(
            p["obstacles.trigger"], p["obstacles.trigger_leg"], p["obstacles.trigger_distance"]
        )
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._state = ""
        self._leg = None
        self._fired = False
        self._next_attempt = 0.0
        self._event_publisher = self.create_publisher(String, p["topics.mission_events"], RELIABLE)
        self.create_subscription(String, p["topics.mission_state"], self._on_state, LATCHED)
        self.create_timer(0.2, self._tick)
        if self._pending:
            self.get_logger().info(
                f"{len(self._pending)} obstacle(s) armed, trigger {p['obstacles.trigger']}"
            )

    def _on_state(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._state = str(payload.get("state", ""))
        self._leg = payload.get("leg")
        if self._state in TERMINAL:
            raise NodeFinished()

    def _triggered(self) -> bool:
        if not self._fired:
            planar = self._pose.planar()
            self._fired = self._trigger.update(
                self._state, self._leg, None if planar is None else planar[0]
            )
        return self._fired

    def _drone_world(self) -> Optional[tuple]:
        world_in_map = self._pose.transform(self._p["frames.world"])
        planar = self._pose.planar()
        if world_in_map is None or planar is None:
            return None
        x, y, _ = world_in_map.inverse().apply_to_point((planar[0][0], planar[0][1], 0.0))
        return x, y

    def _map_point(self, obstacle: BoxObstacle) -> Optional[tuple]:
        world_in_map = self._pose.transform(self._p["frames.world"])
        if world_in_map is None:
            return None
        x, y, _ = world_in_map.apply_to_point((obstacle.x, obstacle.y, 0.0))
        return x, y

    def _tick(self) -> None:
        if not self._pending or not self._triggered():
            return
        now = time.monotonic()
        if now < self._next_attempt:
            return
        obstacle = placed_obstacle(
            self._pending[0], self._p["obstacles.placement"], self._drone_world()
        )
        if obstacle is None:
            return
        if not spawn(self._p["gazebo.world_name"], obstacle, self._p["gazebo.service_timeout_ms"]):
            self._next_attempt = now + self._p["gazebo.retry_period"]
            self.get_logger().warn(f"spawning {obstacle.name} failed, will retry")
            return
        self._pending.pop(0)
        planar = self._pose.planar()
        payload = {
            "source": "obstacle_injector",
            "event": "obstacle_spawned",
            "name": obstacle.name,
            "center_world": (obstacle.x, obstacle.y),
            "center_map": self._map_point(obstacle),
            "size": obstacle.size,
            "trigger": self._p["obstacles.trigger"],
            "placement": self._p["obstacles.placement"],
            "drone_world": self._drone_world(),
            "mission_state": self._state,
            "leg": self._leg,
            "drone_map": planar[0] if planar else None,
        }
        self._event_publisher.publish(json_message(payload))
        self.get_logger().info(
            f"obstacle {obstacle.name} spawned at world ({obstacle.x}, {obstacle.y}), "
            f"map {payload['center_map']}"
        )


def main(args=None) -> int:
    return run_node(ObstacleInjector, args)


def spawn_from_command_line(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Create a box obstacle in the Gazebo world")
    parser.add_argument("x", type=float)
    parser.add_argument("y", type=float)
    parser.add_argument("--size", type=float, nargs=3, default=None, required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--timeout-ms", type=int, default=3000)
    options = parser.parse_args(argv)
    obstacle = BoxObstacle(options.name, options.x, options.y, tuple(options.size))
    if spawn(options.world, obstacle, options.timeout_ms):
        print(f"obstacle {obstacle.name} created at ({obstacle.x}, {obstacle.y})")
        return 0
    print("obstacle was not created", file=sys.stderr)
    return 1
