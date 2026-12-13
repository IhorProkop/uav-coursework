import csv
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..core.geometry import Point
from ..core.run_report import EVENTS_FILE, SUMMARY_FILE, TELEMETRY_FILE, numeric, run_group
CLEARANCE_STEP_M = 0.01


@dataclass
class RunData:
    directory: Path
    summary: Dict[str, Any]
    events: List[Dict[str, Any]] = field(default_factory=list)
    telemetry: List[Dict[str, str]] = field(default_factory=list)

    @property
    def scenario(self) -> str:
        return str(self.summary.get("scenario", ""))

    @property
    def run_id(self) -> str:
        return str(self.summary.get("run_id", self.directory.name))

    @property
    def metrics(self) -> Dict[str, Any]:
        return self.summary.get("metrics", {})

    @property
    def group(self) -> str:
        return run_group(self.summary)

    def first_event(self, name: str, **conditions: Any) -> Optional[Dict[str, Any]]:
        for event in self.events:
            if event.get("event") != name:
                continue
            if all(event.get(key) == value for key, value in conditions.items()):
                return event
        return None

    def event_time(self, name: str, **conditions: Any) -> Optional[float]:
        event = self.first_event(name, **conditions)
        return None if event is None else numeric(event.get("time_s"))


def read_events(path: Path) -> List[Dict[str, Any]]:
    if not path.exists():
        return []
    events = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            events.append(json.loads(line))
    return events


def read_telemetry(path: Path) -> List[Dict[str, str]]:
    if not path.exists():
        return []
    with path.open(encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def load_run(directory: Path) -> RunData:
    directory = Path(directory)
    summary = json.loads((directory / SUMMARY_FILE).read_text(encoding="utf-8"))
    return RunData(
        directory,
        summary,
        read_events(directory / EVENTS_FILE),
        read_telemetry(directory / TELEMETRY_FILE),
    )


def load_runs(root: Path) -> List[RunData]:
    return [load_run(path.parent) for path in sorted(Path(root).glob(f"*/*/{SUMMARY_FILE}"))]


def runs_of(runs: Sequence[RunData], scenario: str) -> List[RunData]:
    return sorted(
        (run for run in runs if run.scenario == scenario), key=lambda run: run.run_id
    )


def box_distance(point: Point, center: Point, size: Sequence[float]) -> float:
    dx = max(abs(point[0] - center[0]) - size[0] / 2.0, 0.0)
    dy = max(abs(point[1] - center[1]) - size[1] / 2.0, 0.0)
    return math.hypot(dx, dy)


def densified(points: Sequence[Point], step: float = CLEARANCE_STEP_M) -> List[Point]:
    if len(points) < 2:
        return list(points)
    result = [tuple(points[0])]
    for start, end in zip(points, points[1:]):
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        count = max(1, int(math.ceil(length / step)))
        for index in range(1, count + 1):
            ratio = index / count
            result.append(
                (start[0] + ratio * (end[0] - start[0]), start[1] + ratio * (end[1] - start[1]))
            )
    return result


def obstacle_boxes_of(run: RunData) -> List[Tuple[Point, Sequence[float]]]:
    boxes = []
    for item in run.summary.get("obstacles") or []:
        center = item.get("center_map")
        size = item.get("size")
        if center and size:
            boxes.append((tuple(center), size))
    return boxes


def nearest_box_distance(point: Point, boxes) -> Optional[float]:
    if not boxes:
        return None
    return min(box_distance(point, center, size) for center, size in boxes)


def plans_after_obstacle(run: RunData) -> List[Dict[str, Any]]:
    spawned = [
        numeric(event.get("time_s"))
        for event in run.events
        if event.get("event") == "obstacle_spawned"
    ]
    spawned = [value for value in spawned if value is not None]
    since = min(spawned) if spawned else None
    return [
        event
        for event in run.events
        if event.get("event") == "path_published"
        and (since is None or (numeric(event.get("time_s")) or 0.0) >= since)
    ]


def plan_clearance(run: RunData) -> Optional[float]:
    boxes = obstacle_boxes_of(run)
    if not boxes:
        return None
    values = []
    for plan in plans_after_obstacle(run):
        points = [tuple(point) for point in plan.get("points") or []]
        if plan.get("escaped_from_blocked_start"):
            points = points[1:]
        for point in densified(points):
            values.append(nearest_box_distance(point, boxes))
    return min(values) if values else None


def trajectory(run: RunData, states: Optional[Sequence[str]] = None) -> List[Tuple[float, Point]]:
    samples = []
    for row in run.telemetry:
        x, y, time_s = numeric(row.get("x_map")), numeric(row.get("y_map")), numeric(
            row.get("time_s")
        )
        if x is None or y is None or time_s is None:
            continue
        if states is not None and row.get("state") not in states:
            continue
        samples.append((time_s, (x, y)))
    return samples


FLYING_STATES = (
    "waiting_for_path",
    "following_path",
    "replanning",
    "holding_at_waypoint",
)


def after_obstacle_spawned(run: RunData, samples):
    spawned_at = run.event_time("obstacle_spawned")
    if spawned_at is None:
        return list(samples)
    return [sample for sample in samples if sample[0] >= spawned_at]


def trajectory_clearance(run: RunData) -> Optional[float]:
    boxes = obstacle_boxes_of(run)
    samples = after_obstacle_spawned(run, trajectory(run, FLYING_STATES))
    if not boxes or not samples:
        return None
    return min(nearest_box_distance(point, boxes) for _, point in samples)


def clearance_series(run: RunData) -> List[Tuple[float, float]]:
    boxes = obstacle_boxes_of(run)
    if not boxes:
        return []
    return [
        (time_s, nearest_box_distance(point, boxes))
        for time_s, point in after_obstacle_spawned(run, trajectory(run))
    ]


def lidar_series(run: RunData) -> List[Tuple[float, float]]:
    series = []
    for row in run.telemetry:
        time_s, value = numeric(row.get("time_s")), numeric(row.get("min_range"))
        if time_s is not None and value is not None and row.get("state") in FLYING_STATES:
            series.append((time_s, value))
    return series


def horizontal_speed(row: Dict[str, str], prefix: str) -> float:
    if prefix == "command":
        vx = numeric(row.get("vx_command")) or 0.0
        vy = numeric(row.get("vy_command")) or 0.0
        return math.hypot(vx, vy)
    return numeric(row.get("speed_actual")) or 0.0


def time_speed_below(run: RunData, after: Optional[float], threshold: float) -> Optional[float]:
    if after is None:
        return None
    for row in run.telemetry:
        time_s = numeric(row.get("time_s"))
        if time_s is not None and time_s >= after and horizontal_speed(row, "actual") < threshold:
            return time_s
    return None
