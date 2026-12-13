import time
from typing import Any, Dict, Optional

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

from ..core.configuration import PlanningParameters, build_pipeline
from ..core.grid_map import GridMap
from ..core.obstacle_layer import ObstacleLayer
from ..core.path_tracking import PathTracker
from ..core.plan_report import (
    escape_description,
    margin_escape_event,
    occupancy_values,
    plan_info_payload,
)
from ..core.planning import PlanningError
from ..core.replan_policy import ReplanSchedule, ValidationSettings, detect_path_problem
from ..core.scan_projection import scan_hit_points
from ..ros_support.messages import (
    LATCHED,
    RELIABLE,
    grid_map_from_message,
    json_message,
    parse_json,
    path_message,
    stamp_key,
)
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import FLAG, INTEGER, NUMBER, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource

PARAMETERS = {
    "frames.map": TEXT,
    "frames.body": TEXT,
    "topics.map": TEXT,
    "topics.scan": TEXT,
    "topics.mission_goal": TEXT,
    "topics.mission_state": TEXT,
    "topics.mission_events": TEXT,
    "topics.planned_path": TEXT,
    "topics.plan_info": TEXT,
    "topics.planner_status": TEXT,
    "topics.replan_request": TEXT,
    "topics.planning_grid": TEXT,
    "planning.algorithm": TEXT,
    "planning.heuristic": TEXT,
    "planning.connectivity": INTEGER,
    "planning.heuristic_weight": NUMBER,
    "planning.safety_margin": NUMBER,
    "planning.smoothing": TEXT,
    "planning.unknown_cost_factor": NUMBER,
    "planning.allow_unknown": FLAG,
    "planning.start_escape_distance": NUMBER,
    "planning.tracking_allowance": NUMBER,
    "validation.margin": NUMBER,
    "validation.skip_distance": NUMBER,
    "validation.off_path_distance": NUMBER,
    "validation.period": NUMBER,
    "obstacle_layer.enabled": FLAG,
    "obstacle_layer.min_hits": INTEGER,
    "obstacle_layer.max_range": NUMBER,
    "replan.brake_duration": NUMBER,
    "replan.timeout": NUMBER,
    "replan.retry_period": NUMBER,
    "planning_grid.publish_period": NUMBER,
}

FOLLOWING = "following_path"
TERMINAL = ("finished", "failed")


class Planner(Node):
    def __init__(self):
        super().__init__("planner")
        p = load_parameters(self, PARAMETERS)
        self._p = p
        self._pipeline = build_pipeline(
            PlanningParameters(
                algorithm=p["planning.algorithm"],
                heuristic=p["planning.heuristic"],
                connectivity=p["planning.connectivity"],
                heuristic_weight=p["planning.heuristic_weight"],
                safety_margin=p["planning.safety_margin"],
                smoothing=p["planning.smoothing"],
                unknown_cost_factor=p["planning.unknown_cost_factor"],
                allow_unknown=p["planning.allow_unknown"],
                start_escape_distance=p["planning.start_escape_distance"],
                tracking_allowance=p["planning.tracking_allowance"],
            )
        )
        self._validation = ValidationSettings(
            p["validation.skip_distance"], p["validation.off_path_distance"]
        )
        self._schedule = ReplanSchedule(
            p["replan.brake_duration"], p["replan.timeout"], p["replan.retry_period"]
        )
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._layer: Optional[ObstacleLayer] = None
        self._map: Optional[GridMap] = None
        self._goal = None
        self._goal_stamp = None
        self._leg = None
        self._tracker: Optional[PathTracker] = None
        self._is_replan = False
        self._replan_reason = ""
        self._mission_state = ""
        self._last_grid_publish = 0.0

        self._path_publisher = self.create_publisher(Path, p["topics.planned_path"], LATCHED)
        self._info_publisher = self.create_publisher(String, p["topics.plan_info"], RELIABLE)
        self._status_publisher = self.create_publisher(
            String, p["topics.planner_status"], RELIABLE
        )
        self._event_publisher = self.create_publisher(String, p["topics.mission_events"], RELIABLE)
        self._grid_publisher = self.create_publisher(
            OccupancyGrid, p["topics.planning_grid"], LATCHED
        )
        self.create_subscription(OccupancyGrid, p["topics.map"], self._on_map, LATCHED)
        self.create_subscription(
            LaserScan, p["topics.scan"], self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(PoseStamped, p["topics.mission_goal"], self._on_goal, LATCHED)
        self.create_subscription(String, p["topics.mission_state"], self._on_state, LATCHED)
        self.create_subscription(
            Empty, p["topics.replan_request"], self._on_replan_request, RELIABLE
        )
        self.create_timer(p["validation.period"], self._tick)
        self.get_logger().info(
            f"planner {self._pipeline.planner.name}, heuristic {p['planning.heuristic']}, "
            f"{p['planning.connectivity']}-connected, margin {p['planning.safety_margin']} m, "
            f"inflation {self._pipeline.settings.inflation_radius:.2f} m"
        )

    def _on_map(self, message: OccupancyGrid) -> None:
        self._map = grid_map_from_message(message)
        if self._layer is None and self._p["obstacle_layer.enabled"]:
            self._layer = ObstacleLayer(self._map.resolution, self._p["obstacle_layer.min_hits"])

    def _on_scan(self, message: LaserScan) -> None:
        if self._layer is None:
            return
        sensor = self._pose.transform(message.header.frame_id)
        if sensor is None:
            return
        self._layer.add_points(
            scan_hit_points(
                message.ranges,
                message.angle_min,
                message.angle_increment,
                message.range_min,
                message.range_max,
                sensor,
                self._p["obstacle_layer.max_range"],
            )
        )

    def _on_goal(self, message: PoseStamped) -> None:
        self._goal = (message.pose.position.x, message.pose.position.y)
        self._goal_stamp = stamp_key(message.header.stamp)
        self._tracker = None
        self._is_replan = False
        self._schedule.cancel()
        self._schedule.request(time.monotonic(), brake=False)

    def _on_state(self, message: String) -> None:
        payload = parse_json(message)
        if payload is None:
            return
        self._mission_state = str(payload.get("state", ""))
        self._leg = payload.get("leg")
        if self._mission_state in TERMINAL:
            self._publish_cancel()
            raise NodeFinished()

    def _on_replan_request(self, _message: Empty) -> None:
        if self._goal is not None and self._tracker is not None:
            self._start_replan("replan requested by mission manager")

    def _status(self, status: str, **fields: Any) -> None:
        payload: Dict[str, Any] = {
            "status": status,
            "goal": self._goal,
            "goal_stamp": self._goal_stamp,
            "leg": self._leg,
        }
        payload.update(fields)
        self._status_publisher.publish(json_message(payload))
        event = dict(payload, source="planner", event=status)
        self._event_publisher.publish(json_message(event))

    def _publish_cancel(self) -> None:
        self._path_publisher.publish(
            path_message([], self._p["frames.map"], self.get_clock().now().to_msg())
        )

    def _start_replan(self, reason: str) -> None:
        if not self._schedule.request(time.monotonic(), brake=True):
            return
        self._tracker = None
        self._is_replan = True
        self._replan_reason = reason
        self._publish_cancel()
        self._status("path_blocked" if "blocked" in reason else "replanning", reason=reason)
        self.get_logger().warn(f"path cancelled: {reason}")

    def _merged_map(self) -> Optional[GridMap]:
        if self._map is None:
            return None
        if self._layer is None:
            return self._map
        return self._layer.merged_with(self._map)

    def _tick(self) -> None:
        now = time.monotonic()
        merged = self._merged_map()
        if merged is None:
            return
        self._maybe_publish_grid(merged, now)
        planar = self._pose.planar()
        if planar is None:
            return
        position, _, _ = planar
        if self._tracker is not None and self._mission_state == FOLLOWING:
            self._validate(merged, position)
        if self._schedule.is_due(now):
            self._plan(merged, position, now)

    def _validate(self, merged: GridMap, position) -> None:
        self._tracker.update(position)
        grid = self._pipeline.build_grid(merged, self._p["validation.margin"])
        problem = detect_path_problem(self._tracker, grid, self._validation)
        if problem is not None:
            self._start_replan(f"path {problem.value} at ({position[0]:.2f}, {position[1]:.2f})")

    def _plan(self, merged: GridMap, position, now: float) -> None:
        started = time.perf_counter()
        try:
            planned = self._pipeline.plan(merged, position, self._goal)
        except PlanningError as error:
            gave_up = self._schedule.record_failure(now)
            self.get_logger().warn(f"planning failed: {error}")
            if gave_up:
                self._schedule.cancel()
                self._status("no_path", reason=str(error))
            else:
                self._status("planning_failed", reason=str(error))
            return
        self._schedule.record_success()
        self._tracker = PathTracker(planned.points, 0.1, 1.0)
        self._path_publisher.publish(
            path_message(planned.points, self._p["frames.map"], self.get_clock().now().to_msg())
        )
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        info = plan_info_payload(
            planned,
            self._pipeline.settings,
            self._goal,
            self._goal_stamp,
            self._leg,
            self._replan_reason if self._is_replan else None,
            position,
            elapsed_ms,
            self._pipeline.planner.name,
        )
        self._info_publisher.publish(json_message(info))
        self._event_publisher.publish(
            json_message(dict(info, source="planner", event="path_published"))
        )
        escape = margin_escape_event(info)
        if escape is not None:
            self._event_publisher.publish(json_message(escape))
            self.get_logger().warn(escape_description(escape))
        self.get_logger().info(
            f"path to {self._goal} published: {planned.length:.2f} m, "
            f"{planned.expanded_cells} cells expanded, {elapsed_ms:.1f} ms, "
            f"{'replan' if self._is_replan else 'initial'}"
        )

    def _maybe_publish_grid(self, merged: GridMap, now: float) -> None:
        if now - self._last_grid_publish < self._p["planning_grid.publish_period"]:
            return
        self._last_grid_publish = now
        grid = self._pipeline.build_grid(merged)
        message = OccupancyGrid()
        message.header.frame_id = self._p["frames.map"]
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.resolution = float(merged.resolution)
        message.info.width = merged.width
        message.info.height = merged.height
        message.info.origin.position.x = merged.origin_x
        message.info.origin.position.y = merged.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = occupancy_values(grid)
        self._grid_publisher.publish(message)

    def on_shutdown(self) -> None:
        self._publish_cancel()


def main(args=None) -> int:
    return run_node(Planner, args)
