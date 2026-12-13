import csv
import json
import math
from datetime import datetime

import pytest

from uav_mission.core.configuration import (
    MotionParameters,
    PlanningParameters,
    build_follower_settings,
    build_pipeline,
)
from uav_mission.core.limits import ParameterError
from uav_mission.core.path_processing import SmoothingMode
from uav_mission.core.planning import PlannerConfigurationError
from uav_mission.core.run_report import (
    EVENTS_FILE,
    TABLE_COLUMNS,
    append_event,
    json_ready,
    load_summaries,
    numeric,
    run_directory,
    run_identifier,
    safe_name,
    table_row,
    write_summary,
    write_table,
    write_telemetry,
)

STARTED = datetime(2026, 12, 13, 9, 5, 7)


def test_run_directory_is_grouped_by_scenario(tmp_path):
    assert run_identifier(STARTED) == "20261213_090507"
    assert run_directory(tmp_path, "t5 tolerance/0.10", STARTED) == (
        tmp_path / "t5_tolerance_0.10" / "20261213_090507"
    )


def test_safe_name_rejects_empty_names():
    assert safe_name(" t2_route ") == "t2_route"
    with pytest.raises(ValueError):
        safe_name("///")


def test_json_ready_replaces_non_finite_numbers():
    assert json_ready({"a": math.inf, "b": [1.0, math.nan], "c": (2, "x")}) == {
        "a": None,
        "b": [1.0, None],
        "c": [2, "x"],
    }


def test_summary_is_written_as_utf8_json(tmp_path):
    path = write_summary(tmp_path / "run", {"scenario": "t2", "note": "точка", "x": math.inf})
    loaded = json.loads(path.read_text(encoding="utf-8"))
    assert loaded == {"scenario": "t2", "note": "точка", "x": None}


def test_telemetry_rows_are_formatted(tmp_path):
    path = write_telemetry(
        tmp_path, ["t", "x", "state"], [[0.0, 1.23456, "ready"], [0.1, None, "x"]]
    )
    rows = list(csv.reader(path.open(encoding="utf-8")))
    assert rows == [["t", "x", "state"], ["0.0000", "1.2346", "ready"], ["0.1000", "", "x"]]


def test_telemetry_rejects_wrong_row_length(tmp_path):
    with pytest.raises(ValueError):
        write_telemetry(tmp_path, ["t", "x"], [[0.0]])


def test_events_are_appended_as_json_lines(tmp_path):
    append_event(tmp_path, {"event": "takeoff"})
    append_event(tmp_path, {"event": "landed", "t": math.nan})
    lines = (tmp_path / EVENTS_FILE).read_text(encoding="utf-8").splitlines()
    assert [json.loads(line) for line in lines] == [
        {"event": "takeoff"},
        {"event": "landed", "t": None},
    ]


def test_table_rows_merge_summary_and_metrics(tmp_path):
    summary = {
        "scenario": "t5_tolerance_0.10",
        "run_id": "r1",
        "metrics": {"replans": 0, "success": True, "studied_parameter": "tolerance"},
    }
    row = table_row(summary)
    assert row["scenario"] == "t5_tolerance_0.10"
    assert row["replans"] == 0
    assert row["success"] is True
    assert row["mission_duration_s"] is None
    write_summary(tmp_path / "t5" / "r1", summary)
    write_summary(tmp_path / "t2" / "r2", {"scenario": "t2", "run_id": "r2"})
    loaded = load_summaries(tmp_path)
    assert [item["run_id"] for item in loaded] == ["r2", "r1"]
    table = write_table(tmp_path / "out" / "table.csv", [row])
    rows = list(csv.DictReader(table.open(encoding="utf-8")))
    assert tuple(rows[0].keys()) == TABLE_COLUMNS
    assert rows[0]["replans"] == "0"


@pytest.mark.parametrize(
    "value, expected",
    [(1, 1.0), ("2.5", 2.5), (None, None), (True, None), ("x", None), (math.inf, None)],
)
def test_numeric_conversion(value, expected):
    assert numeric(value) == expected


def planning_parameters(**overrides):
    values = dict(
        algorithm="astar",
        heuristic="manhattan",
        connectivity=4,
        heuristic_weight=1.0,
        safety_margin=0.6,
        smoothing="until_stable",
        unknown_cost_factor=3.0,
        allow_unknown=True,
        start_escape_distance=0.5,
    )
    values.update(overrides)
    return PlanningParameters(**values)


def motion_parameters(**overrides):
    values = dict(
        speed_limit=0.6,
        min_speed=0.1,
        approach_gain=0.8,
        corner_speed=0.3,
        corner_gain=1.0,
        max_acceleration=0.5,
        lookahead_distance=0.4,
        search_window=1.0,
        waypoint_tolerance=0.2,
    )
    values.update(overrides)
    return MotionParameters(**values)


def test_variant_pipeline_is_built_from_parameters():
    pipeline = build_pipeline(planning_parameters())
    assert pipeline.planner.name == "astar"
    assert pipeline.settings.safety_margin == 0.6
    assert pipeline.settings.smoothing_mode is SmoothingMode.UNTIL_STABLE


def test_pipeline_rejects_small_margin_and_bad_algorithm():
    with pytest.raises(ParameterError):
        build_pipeline(planning_parameters(safety_margin=0.2))
    with pytest.raises(PlannerConfigurationError):
        build_pipeline(planning_parameters(heuristic="euclidean"))
    with pytest.raises(ValueError):
        build_pipeline(planning_parameters(smoothing="sometimes"))


def test_follower_settings_respect_speed_limit():
    settings = build_follower_settings(motion_parameters(corner_speed=0.9))
    assert settings.goal_speed.max_speed == 0.6
    assert settings.corner_speed.min_speed == 0.6
    assert settings.arrival_tolerance == 0.2


def test_follower_settings_reject_out_of_range_values():
    with pytest.raises(ParameterError):
        build_follower_settings(motion_parameters(speed_limit=1.5))
    with pytest.raises(ParameterError):
        build_follower_settings(motion_parameters(waypoint_tolerance=0.0))


def test_tracking_allowance_widens_inflation_but_keeps_variant_margin():
    pipeline = build_pipeline(planning_parameters(tracking_allowance=0.1))
    assert pipeline.settings.safety_margin == 0.6
    assert pipeline.settings.inflation_radius == pytest.approx(0.7)
    with pytest.raises(ParameterError):
        build_pipeline(planning_parameters(tracking_allowance=-0.05))


def test_follower_settings_carry_corner_lookahead():
    settings = build_follower_settings(motion_parameters(corner_lookahead_distance=0.2))
    assert settings.corner_lookahead_distance == 0.2
    assert build_follower_settings(motion_parameters()).corner_lookahead_distance is None
