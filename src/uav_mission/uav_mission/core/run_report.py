import csv
import json
import math
import re
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence

SUMMARY_FILE = "summary.json"
TELEMETRY_FILE = "telemetry.csv"
EVENTS_FILE = "events.jsonl"

SAFE_ABORT_OUTCOME = "safe_abort"
NOMINAL_GROUP = "nominal"
EMERGENCY_GROUP = "emergency"

TABLE_COLUMNS = (
    "group",
    "scenario",
    "run_id",
    "studied_parameter",
    "parameter_value",
    "success",
    "waypoints_reached",
    "planned_path_length_m",
    "travelled_distance_m",
    "planning_time_mean_ms",
    "planning_time_max_ms",
    "expanded_cells",
    "replans",
    "orthogonal_moves",
    "diagonal_moves",
    "turns",
    "mission_duration_s",
    "min_obstacle_distance_m",
    "waypoint_error_mean_m",
    "waypoint_error_max_m",
    "final_state",
    "expected_outcome",
    "expectation_met",
    "finish_reason",
)

_UNSAFE_NAME = re.compile(r"[^A-Za-z0-9_.-]+")


def safe_name(text: str) -> str:
    cleaned = _UNSAFE_NAME.sub("_", text.strip()).strip("_")
    if not cleaned:
        raise ValueError("name must contain at least one allowed character")
    return cleaned


def run_identifier(started: datetime) -> str:
    return started.strftime("%Y%m%d_%H%M%S")


def run_directory(root: Path, scenario: str, started: datetime) -> Path:
    return Path(root) / safe_name(scenario) / run_identifier(started)


def json_ready(value: Any) -> Any:
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, Mapping):
        return {str(key): json_ready(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_ready(item) for item in value]
    return value


def write_summary(directory: Path, summary: Mapping[str, Any]) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / SUMMARY_FILE
    path.write_text(
        json.dumps(json_ready(summary), indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return path


def write_telemetry(
    directory: Path, columns: Sequence[str], rows: Iterable[Sequence[Any]]
) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / TELEMETRY_FILE
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for row in rows:
            if len(row) != len(columns):
                raise ValueError("telemetry row length does not match the header")
            writer.writerow([_csv_cell(value) for value in row])
    return path


def append_event(directory: Path, event: Mapping[str, Any]) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / EVENTS_FILE).open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(json_ready(event), ensure_ascii=False) + "\n")


def _csv_cell(value: Any) -> Any:
    if isinstance(value, float):
        return f"{value:.4f}" if math.isfinite(value) else ""
    if value is None:
        return ""
    return value


def run_group(summary: Mapping[str, Any]) -> str:
    if summary.get("expected_outcome") == SAFE_ABORT_OUTCOME:
        return EMERGENCY_GROUP
    return NOMINAL_GROUP


def table_row(summary: Mapping[str, Any]) -> Dict[str, Any]:
    metrics = summary.get("metrics", {})
    row: Dict[str, Any] = {"group": run_group(summary)}
    for column in TABLE_COLUMNS[1:]:
        if column in summary:
            row[column] = summary[column]
        else:
            row[column] = metrics.get(column)
    return row


def load_summaries(root: Path) -> List[Dict[str, Any]]:
    summaries = []
    for path in sorted(Path(root).glob(f"*/*/{SUMMARY_FILE}")):
        summaries.append(json.loads(path.read_text(encoding="utf-8")))
    summaries.sort(
        key=lambda summary: (run_group(summary) != NOMINAL_GROUP, str(summary.get("scenario")))
    )
    return summaries


def write_table(path: Path, rows: Iterable[Mapping[str, Any]]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=TABLE_COLUMNS)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: _csv_cell(row.get(key)) for key in TABLE_COLUMNS})
    return path


def numeric(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None
