import os
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from ..core.map_files import save_map
from ..core.metrics import MissionMetrics
from ..core.run_report import append_event, run_directory, write_summary, write_telemetry
from ..core.run_summary import (
    CommandLog,
    expectation_met,
    flight_performed,
    mission_success,
    obstacle_boxes,
    plan_record_from_payload,
    safety_outcome,
    safety_stop_count,
    waypoint_record_from_payload,
)
from ..reporting.route_plot import draw_route
from ..ros_support.messages import LATCHED, RELIABLE, grid_map_from_message, parse_json
from ..ros_support.height_source import AutopilotPose
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import INTEGER, NUMBER, NUMBERS, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource

PARAMETERS = {
    "scenario": TEXT,
    "experiment.studied_parameter": TEXT,
    "experiment.parameter_value": TEXT,
    "experiment.expected_outcome": TEXT,
    "output.directory": TEXT,
    "output.telemetry_period": NUMBER,
    "output.finish_delay": NUMBER,
    "frames.map": TEXT,
    "frames.body": TEXT,
    "topics.mission_state": TEXT,
    "topics.mission_events": TEXT,
    "topics.plan_info": TEXT,
    "topics.waypoint_results": TEXT,
    "topics.safety_status": TEXT,
    "topics.odometry": TEXT,
    "topics.autopilot_pose": TEXT,
    "topics.velocity_command": TEXT,
    "topics.map": TEXT,
    "route.code": TEXT,
    "route.offsets_x": NUMBERS,
    "route.offsets_y": NUMBERS,
    "mission.waypoint_tolerance": NUMBER,
    "mission.flight_altitude": NUMBER,
    "planning.algorithm": TEXT,
    "planning.heuristic": TEXT,
    "planning.connectivity": INTEGER,
    "planning.heuristic_weight": NUMBER,
    "planning.safety_margin": NUMBER,
    "planning.smoothing": TEXT,
    "planning.tracking_allowance": NUMBER,
    "motion.speed_limit": NUMBER,
    "safety.stop_distance": NUMBER,
    "safety.critical_distance": NUMBER,
    "motion.lookahead_distance": NUMBER,
    "motion.corner_lookahead_distance": NUMBER,
}

FLIGHT_STATES = frozenset(
    {
        "taking_off",
        "waiting_for_path",
        "following_path",
        "replanning",
        "holding_at_waypoint",
        "landing",
        "waiting_for_landing",
        "failsafe_landing",
    }
)
TERMINAL = ("finished", "failed")
TELEMETRY_COLUMNS = (
    "time_s",
    "state",
    "leg",
    "x_map",
    "y_map",
    "height",
    "x_world",
    "y_world",
    "speed_actual",
    "vx_command",
    "vy_command",
    "vz_command",
    "safety_level",
    "min_range",
)


class MissionLogger(Node):
    def __init__(self):
        super().__init__("mission_logger")
        p = load_parameters(self, PARAMETERS)
        self._p = p
        self._started_wall = datetime.now()
        root = Path(os.path.expanduser(p["output.directory"]))
        self._directory = run_directory(root, p["scenario"], self._started_wall)
        self._metrics = MissionMetrics(
            p["experiment.studied_parameter"], p["experiment.parameter_value"]
        )
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._autopilot = AutopilotPose(self, p["topics.autopilot_pose"])
        self._state: Dict[str, Any] = {"state": "unknown"}
        self._safety: Dict[str, Any] = {}
        self._odometry: Optional[Odometry] = None
        self._command = (0.0, 0.0, 0.0)
        self._map_message: Optional[OccupancyGrid] = None
        self._rows: List[List[Any]] = []
        self._trajectory: List[tuple] = []
        self._plans: List[Dict[str, Any]] = []
        self._waypoints: List[Dict[str, Any]] = []
        self._events: List[Dict[str, Any]] = []
        self._readiness: Dict[str, Any] = {}
        self._route_event: Dict[str, Any] = {}
        self._obstacles: List[Dict[str, Any]] = []
        self._commands = CommandLog()
        self._start_world = None
        self._terminal_at: Optional[float] = None
        self._written = False
        self._t0 = self._sim_now()

        self.create_subscription(String, p["topics.mission_state"], self._on_state, LATCHED)
        self.create_subscription(String, p["topics.mission_events"], self._on_event, RELIABLE)
        self.create_subscription(String, p["topics.plan_info"], self._on_plan, RELIABLE)
        self.create_subscription(String, p["topics.waypoint_results"], self._on_waypoint, RELIABLE)
        self.create_subscription(String, p["topics.safety_status"], self._on_safety, RELIABLE)
        self.create_subscription(
            Odometry, p["topics.odometry"], self._on_odometry, qos_profile_sensor_data
        )
        self.create_subscription(TwistStamped, p["topics.velocity_command"], self._on_command, 10)
        self.create_subscription(OccupancyGrid, p["topics.map"], self._on_map, LATCHED)
        self.create_timer(p["output.telemetry_period"], self._tick)
        self.get_logger().info(f"logging run to {self._directory}")

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _flying(self) -> bool:
        return self._state.get("state") in FLIGHT_STATES

    def _on_state(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        previous = self._state.get("state")
        self._state = payload
        current = payload.get("state")
        self._commands.on_state(current, self._sim_now() - self._t0)
        if current == "taking_off" and previous != "taking_off":
            self._metrics.mark_takeoff_started(self._sim_now())
        if current in TERMINAL and self._terminal_at is None:
            self._terminal_at = time.monotonic()

    def _on_event(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        payload["time_s"] = self._sim_now() - self._t0
        self._events.append(payload)
        append_event(self._directory, payload)
        name = payload.get("event")
        if name == "readiness":
            self._readiness = payload
        elif name == "route_loaded":
            self._route_event = payload
            if self._odometry is not None:
                position = self._odometry.pose.pose.position
                self._start_world = (position.x, position.y)
        elif name == "landing_completed":
            self._metrics.mark_landing_completed(self._sim_now())
        elif name == "obstacle_spawned":
            self._obstacles.append(payload)

    def _on_plan(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._plans.append(payload)
        self._metrics.record_plan(plan_record_from_payload(payload))

    def _on_waypoint(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._waypoints.append(payload)
        record = waypoint_record_from_payload(payload)
        if record is not None:
            self._metrics.record_waypoint(record)

    def _on_safety(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._safety = payload
        value = payload.get("min_range")
        if self._flying() and value is not None:
            self._metrics.record_obstacle_distance(float(value))

    def _on_odometry(self, message: Odometry) -> None:
        self._odometry = message
        if self._flying():
            position = message.pose.pose.position
            self._metrics.record_position((position.x, position.y))

    def _on_command(self, message: TwistStamped) -> None:
        linear = message.twist.linear
        self._command = (linear.x, linear.y, linear.z)
        self._commands.on_command(self._command, self._sim_now() - self._t0)

    def _on_map(self, message: OccupancyGrid) -> None:
        self._map_message = message

    def _tick(self) -> None:
        planar = self._pose.planar()
        odometry = self._odometry
        if planar is not None:
            (x, y), _, _ = planar
            z = self._autopilot.height
            if self._flying():
                self._trajectory.append((x, y))
        else:
            x = y = z = None
        world_x = world_y = speed = None
        if odometry is not None:
            world_x = odometry.pose.pose.position.x
            world_y = odometry.pose.pose.position.y
            twist = odometry.twist.twist.linear
            speed = (twist.x ** 2 + twist.y ** 2) ** 0.5
        self._rows.append(
            [
                self._sim_now() - self._t0,
                self._state.get("state"),
                self._state.get("leg"),
                x,
                y,
                z,
                world_x,
                world_y,
                speed,
                self._command[0],
                self._command[1],
                self._command[2],
                self._safety.get("level"),
                self._safety.get("min_range"),
            ]
        )
        if (
            self._terminal_at is not None
            and time.monotonic() - self._terminal_at >= self._p["output.finish_delay"]
        ):
            self._write("mission reached a terminal state")
            raise NodeFinished()

    def _run_parameters(self) -> Dict[str, Any]:
        groups = ("route", "mission", "planning", "motion", "safety")
        return {key: self._p[key] for key in PARAMETERS if key.split(".")[0] in groups}

    def _write(self, note: str) -> None:
        if self._written:
            return
        self._written = True
        state = self._state.get("state")
        flight = flight_performed(self._events)
        success = mission_success(state, self._waypoints, len(self._p["route.offsets_x"]), flight)
        self._metrics.finish(success, str(self._state.get("reason", note)))
        outcome = safety_outcome(self._events)
        commands = self._commands.summary()
        expected = self._p["experiment.expected_outcome"]
        summary = {
            "scenario": self._p["scenario"],
            "run_id": self._directory.name,
            "started_at": self._started_wall.isoformat(timespec="seconds"),
            "studied_parameter": self._p["experiment.studied_parameter"],
            "parameter_value": self._p["experiment.parameter_value"],
            "expected_outcome": expected,
            "expectation_met": expectation_met(expected, success, state, outcome, commands),
            "final_state": state,
            "finish_reason": self._state.get("reason"),
            "note": note,
            "flight_performed": flight,
            "parameters": self._run_parameters(),
            "readiness": self._readiness.get("checks"),
            "start_map": self._route_event.get("start"),
            "start_world": self._start_world,
            "targets_map": self._route_event.get("targets"),
            "metrics": self._metrics.summary(),
            "waypoints": self._waypoints,
            "plans": self._plans,
            "obstacles": self._obstacles,
            "safety_stops": safety_stop_count(self._events),
            "safety_outcome": outcome,
            "velocity_commands": commands,
        }
        directory = self._directory
        write_telemetry(directory, TELEMETRY_COLUMNS, self._rows)
        grid_map = None
        if self._map_message is not None:
            grid_map = grid_map_from_message(self._map_message)
            summary["map"] = save_map(directory, grid_map)
        write_summary(directory, summary)
        try:
            draw_route(
                directory / "route_map.png",
                grid_map,
                self._plans,
                self._trajectory,
                [tuple(item) for item in (self._route_event.get("targets") or [])],
                obstacle_boxes(self._obstacles),
                f"{self._p['scenario']}: {state}",
            )
        except Exception as error:
            self.get_logger().error(f"route plot failed: {error}")
        self.get_logger().info(f"run saved to {directory}, success={success}")

    def on_shutdown(self) -> None:
        self._write("logger stopped before the mission finished")


def main(args=None) -> int:
    return run_node(MissionLogger, args)
