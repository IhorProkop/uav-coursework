import csv
import math

import numpy as np
import pytest

from uav_mission.core.grid_map import GridMap
from uav_mission.reporting import experiment_report, flight_plots, note_tables, run_data
from uav_mission.reporting.route_plot import draw_route, map_image

OBSTACLE = {"center_map": [2.0, 0.0], "size": [0.4, 0.4, 2.0]}


def obstacle(world):
    return [dict(OBSTACLE, center_world=list(world))]


def t4_events(escape=False):
    events = [
        {"event": "obstacle_spawned", "time_s": 20.0, "drone_map": [0.0, 0.0]},
        {"source": "planner", "event": "path_blocked", "time_s": 20.4},
        {
            "source": "planner",
            "event": "path_published",
            "is_replan": True,
            "time_s": 22.0,
            "planned_length_m": 4.1,
            "expanded_cells": 250,
            "planning_time_ms": 11.5,
            "points": [[0.0, 0.8], [4.0, 0.8]],
            "escaped_from_blocked_start": escape,
        },
    ]
    if escape:
        events.append(
            {"event": "safety_margin_escape", "start_clearance_m": 0.42, "escape_length_m": 0.3}
        )
    return events


def slowing_telemetry(rows_factory):
    rows = rows_factory([(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)], start_time=19.0)
    rows[-1][8] = 0.05
    return rows


@pytest.fixture
def tree(tmp_path, run_writer, telemetry_rows):
    root = tmp_path / "experiments"
    run_writer(
        root, "t1_readiness", "20260101_000001", flight_performed=False,
        readiness={"topic scan": True, "service arm": True},
        events=[{"event": "readiness", "time_s": 2.0}, {"event": "route_loaded", "time_s": 14.2}],
    )
    for index in (2, 3):
        run_writer(
            root, "t2_route", f"20260101_00000{index}",
            telemetry=telemetry_rows([(0.0, 0.0), (1.0, 0.0), (2.0, 1.0)]),
        )
    run_writer(
        root, "t3_static_obstacle", "20260101_000004", obstacles=obstacle((2.6, 0.85)),
        plans=[{"leg": 1, "is_replan": False, "planned_length_m": 3.5, "expanded_cells": 560,
                "turns": 4}],
        events=[
            {"event": "obstacle_spawned", "time_s": 0.0},
            {"event": "path_published", "time_s": 1.0, "points": [[0.0, 0.9], [4.0, 0.9]]},
        ],
        telemetry=telemetry_rows([(0.0, 0.85), (2.0, 0.85), (4.0, 0.85)]),
    )
    run_writer(
        root, "t4_dynamic_obstacle", "20260101_000005", obstacles=obstacle((6.6, 1.25)),
        events=t4_events(escape=True), telemetry=slowing_telemetry(telemetry_rows),
        metrics={"replans": 1, "min_obstacle_distance_m": 0.45},
        safety_outcome={"margin_escapes": 1},
    )
    for index in (6, 7):
        run_writer(
            root, "t4_dynamic_obstacle", f"20260101_00000{index}",
            obstacles=obstacle((6.1, 1.1)), events=t4_events(),
            telemetry=slowing_telemetry(telemetry_rows), metrics={"replans": 1},
        )
    for index, value in enumerate(("0.10", "0.20", "0.40")):
        run_writer(
            root, f"t5_tolerance_0{value[2:]}", f"20260101_00001{index}",
            parameter_value=value,
            metrics={"waypoint_errors_m": [float(value) / 2, float(value) / 3]},
            telemetry=telemetry_rows([(0.0, 0.0), (1.0, 0.0)]),
        )
    run_writer(
        root, "e1_no_path", "20260101_000020", expected_outcome="safe_abort",
        expectation_met=True, final_state="failed",
        metrics={"success": False, "waypoint_errors_m": []},
        safety_outcome={
            "fault_at_s": 20.0, "path_blocked_at_s": 20.4, "no_path_at_s": 32.0,
            "failsafe_at_s": 32.1, "fault_to_failsafe_s": 12.1, "landing_completed_at_s": 38.0,
            "failsafe_reason": "planner gave up: no path",
        },
        velocity_commands={"horizontal_commands_after_stop": 0},
        telemetry=telemetry_rows([(0.0, 0.0), (0.5, 0.0)], start_time=19.0)
        + telemetry_rows([(0.5, 0.0)], start_time=33.0, state="failsafe_landing"),
    )
    return root


def test_runs_are_loaded_with_events_and_telemetry(tree):
    runs = run_data.load_runs(tree)
    assert len(runs) == 11
    t4 = run_data.runs_of(runs, "t4_dynamic_obstacle")
    assert [run.run_id for run in t4] == ["20260101_000005", "20260101_000006",
                                          "20260101_000007"]
    assert t4[0].event_time("obstacle_spawned") == 20.0
    assert t4[0].first_event("path_published", is_replan=True)["expanded_cells"] == 250
    assert t4[0].event_time("missing") is None
    assert t4[0].group == "nominal"
    assert run_data.runs_of(runs, "e1_no_path")[0].group == "emergency"


def test_missing_event_and_telemetry_files_give_empty_lists(tmp_path):
    assert run_data.read_events(tmp_path / "none.jsonl") == []
    assert run_data.read_telemetry(tmp_path / "none.csv") == []


def test_box_distance_and_densified_polyline():
    assert run_data.box_distance((0.0, 0.0), (1.0, 0.0), (0.4, 0.4)) == pytest.approx(0.8)
    assert run_data.box_distance((1.0, 0.1), (1.0, 0.0), (0.4, 0.4)) == 0.0
    points = run_data.densified([(0.0, 0.0), (0.05, 0.0)], 0.01)
    assert len(points) == 6
    assert run_data.densified([(1.0, 1.0)]) == [(1.0, 1.0)]


def test_clearances_use_plans_after_obstacle_and_flight_samples(tree):
    runs = run_data.load_runs(tree)
    t3 = run_data.runs_of(runs, "t3_static_obstacle")[0]
    assert run_data.plan_clearance(t3) == pytest.approx(0.7)
    assert run_data.trajectory_clearance(t3) == pytest.approx(0.65)
    t4 = run_data.runs_of(runs, "t4_dynamic_obstacle")[1]
    assert run_data.plan_clearance(t4) == pytest.approx(0.6)
    t2 = run_data.runs_of(runs, "t2_route")[0]
    assert run_data.plan_clearance(t2) is None
    assert run_data.trajectory_clearance(t2) is None
    assert run_data.clearance_series(t2) == []
    assert len(run_data.clearance_series(t3)) == 3
    assert run_data.lidar_series(t3)[0] == (0.0, 1.2)


def test_clearance_ignores_samples_before_obstacle_appears(tree):
    t3 = run_data.runs_of(run_data.load_runs(tree), "t3_static_obstacle")[0]
    others = [event for event in t3.events if event.get("event") != "obstacle_spawned"]
    t3.events = others
    assert len(run_data.clearance_series(t3)) == 3
    t3.events = others + [{"event": "obstacle_spawned", "time_s": 0.5}]
    assert [time_s for time_s, _ in run_data.clearance_series(t3)] == [1.0, 2.0]
    t3.events = others + [{"event": "obstacle_spawned", "time_s": 1000.0}]
    assert run_data.clearance_series(t3) == []
    assert run_data.trajectory_clearance(t3) is None


def test_escape_segment_is_excluded_from_plan_clearance(tree):
    run = run_data.load_runs(tree)[0]
    run.summary["obstacles"] = obstacle((1.0, 1.0))
    run.events = [
        {
            "event": "path_published",
            "time_s": 1.0,
            "escaped_from_blocked_start": True,
            "points": [[2.0, 0.3], [2.0, 0.9], [4.0, 0.9]],
        }
    ]
    assert run_data.plan_clearance(run) == pytest.approx(0.7)


def test_time_speed_below_threshold(tree):
    t4 = run_data.runs_of(run_data.load_runs(tree), "t4_dynamic_obstacle")[0]
    assert run_data.time_speed_below(t4, 19.5, 0.1) == 21.0
    assert run_data.time_speed_below(t4, None, 0.1) is None
    assert run_data.time_speed_below(t4, 30.0, 0.1) is None
    row = {"vx_command": "0.3", "vy_command": "0.4", "speed_actual": ""}
    assert run_data.horizontal_speed(row, "command") == pytest.approx(0.5)
    assert run_data.horizontal_speed(row, "actual") == 0.0


def test_number_formatting_uses_decimal_comma():
    assert note_tables.fmt(0.1234, 3) == "0,123"
    assert note_tables.fmt(None) == "-"
    assert note_tables.fmt("x") == "-"
    assert note_tables.fmt_range([], 1) == "-"
    assert note_tables.fmt_range([2.0], 1) == "2,0"
    assert note_tables.fmt_range([1.0, 2.0, 3.0], 1) == "2,0 [1,0..3,0]"
    assert note_tables.point_text(None) == "-"
    assert note_tables.scenario_title("t2_route") == "Т2"
    assert note_tables.scenario_title("custom") == "custom"


def test_markdown_table_layout():
    text = note_tables.markdown_table(["a", "b"], [["1", "2"]])
    assert text.splitlines() == ["| a | b |", "|---|---|", "| 1 | 2 |"]


def test_report_markdown_contains_every_group(tree):
    text = note_tables.report_markdown(run_data.load_runs(tree))
    for title in ("## Зведення", "## Т1", "## Т2", "## Т3", "## Т4", "## Т5",
                  "## Аварійні сценарії"):
        assert title in text
    assert "| 20260101_000001 | 2 з 2 | 2,0 | 14,2 | finished |" in text
    assert "| Т4 (6,10; 1,10) | 2 / 2 |" in text
    assert "| Т4 (6,60; 1,25) | 1 / 1 |" in text
    assert "так: 0,42 м -> +0,30 м" in text
    assert "| (6,60; 1,25) | 20,00 | 1,80 | 20,40 |" in text
    assert "| 3,50 / 560 / 4 |" in text
    assert "0,700 / 0,650 / 1,100" in text
    assert "| А1 шляху немає | 20260101_000020 | 20,00 | 20,40 | 32,00 |" in text
    assert "planner gave up: no path" in text
    assert "| 0,10 | 1 з 1 |" in text


def test_report_without_runs_has_only_summary():
    assert note_tables.report_markdown([]).startswith("## Зведення")


def test_summary_and_t5_tables_handle_missing_values(tree):
    runs = run_data.load_runs(tree)
    t1 = run_data.runs_of(runs, "t1_readiness")
    assert "| Т1 | 1 / 1 | - |" in note_tables.summary_table(t1)
    t3 = run_data.runs_of(runs, "t3_static_obstacle")[0]
    t3.summary["plans"] = []
    assert "| - / - / - |" in note_tables.t3_table([t3])
    t4 = run_data.runs_of(runs, "t4_dynamic_obstacle")[1]
    t4.events = []
    t4.summary["obstacles"] = []
    row = note_tables.t4_table([t4]).splitlines()[-1]
    assert row.startswith("| 20260101_000006 | - | - | - | - |")
    assert "ні" in row


def test_most_common_location_prefers_repeated_coordinates(tree):
    runs = run_data.runs_of(run_data.load_runs(tree), "t4_dynamic_obstacle")
    chosen = flight_plots.most_common_location_latest(runs, note_tables.obstacle_world)
    assert chosen.run_id == "20260101_000007"
    assert flight_plots.most_common_location_latest([], note_tables.obstacle_world) is None


def test_build_report_creates_tables_and_figures(tree):
    created = experiment_report.build_report(tree)
    names = {path.name for path in created}
    assert names == {
        "summary_all_runs.csv",
        "t5_tolerance_table.csv",
        "t5_waypoint_errors.png",
        "t5_metrics.png",
        "t2_route_speed.png",
        "t4_dynamic_obstacle_speed.png",
        "obstacle_clearance.png",
        "emergency_timeline.png",
        "report_tables.md",
    }
    for path in created:
        assert path.stat().st_size > 0
    rows = list(csv.DictReader((tree / "summary_all_runs.csv").open(encoding="utf-8")))
    assert [row["group"] for row in rows].count("emergency") == 1
    assert rows[-1]["scenario"] == "e1_no_path"
    t5 = list(csv.DictReader((tree / "t5_tolerance_table.csv").open(encoding="utf-8")))
    assert [row["parameter_value"] for row in t5] == ["0.10", "0.20", "0.40"]


def test_margin_escape_run_and_obstacle_titles(tree):
    runs = run_data.load_runs(tree)
    escape = experiment_report.margin_escape_run(runs)
    assert escape.run_id == "20260101_000005"
    assert experiment_report.obstacle_title(escape) == "Т4 (6,60; 1,25)"
    t2 = run_data.runs_of(runs, "t2_route")[0]
    assert experiment_report.obstacle_title(t2) == "Т2"
    assert experiment_report.margin_escape_run(run_data.runs_of(runs, "t2_route")) is None


def test_build_report_on_empty_directory(tmp_path):
    created = experiment_report.build_report(tmp_path)
    assert {path.name for path in created} == {"summary_all_runs.csv", "report_tables.md"}


def test_main_prints_created_files(tree, capsys):
    assert experiment_report.main(["--experiments", str(tree)]) == 0
    assert "report_tables.md" in capsys.readouterr().out


def test_t5_statistics_and_spans():
    runs = [
        {"metrics": {"success": True, "mission_duration_s": 50.0, "replans": 0}},
        {"metrics": {"success": False, "mission_duration_s": 52.0, "replans": None}},
    ]
    row = experiment_report.t5_table({"0.20": runs})[0]
    assert row["success_runs"] == 1
    assert row["mission_duration_s"] == 51.0
    assert row["replans"] == 0
    assert row["planned_path_length_m"] is None
    spans = experiment_report.state_spans(
        [0.0, 1.0, 2.0, 3.0], ["a", "hold", "hold", "hold"], ("hold",)
    )
    assert spans == [(1.0, 3.0, "hold")]
    assert experiment_report.state_spans([0.0, 1.0], ["hold", "a"], ("hold",)) == [
        (0.0, 1.0, "hold")
    ]


def grid_map():
    data = np.zeros((20, 30), dtype=int)
    data[0, :] = 100
    data[5, 5] = -1
    return GridMap(data, 0.1, -1.0, -1.0)


def test_route_plot_with_map_plans_and_obstacles(tmp_path):
    image = map_image(grid_map())
    assert image[0, 0] == 0.0
    assert image[5, 5] == 0.75
    assert image[10, 10] == 1.0
    output = draw_route(
        tmp_path / "plots" / "route.png",
        grid_map(),
        [
            {"points": [[0.0, 0.0], [1.0, 0.5]], "is_replan": False},
            {"points": [[1.0, 0.5], [1.5, 0.5]], "is_replan": True},
            {"points": [[0.0, 0.0]]},
        ],
        [(0.0, 0.0), (1.0, 0.4)],
        [(1.0, 0.5), (1.5, 0.5)],
        [((0.5, 0.5), (0.4, 0.4))],
        "test",
    )
    assert output.exists()


def test_route_plot_without_map_or_trajectory(tmp_path):
    output = draw_route(tmp_path / "empty.png", None, [], [], [], [], "empty")
    assert output.stat().st_size > 0
    assert math.isfinite(output.stat().st_size)


def test_repeated_runs_profiles_and_partial_records(tree, run_writer, telemetry_rows):
    rows = telemetry_rows([(0.0, 0.0), (0.2, 0.0)], start_time=0.0)
    rows += telemetry_rows([(0.2, 0.0), (0.2, 0.0)], start_time=2.0, state="replanning")
    rows += telemetry_rows([(0.3, 0.0)], start_time=4.0, state="holding_at_waypoint")
    rows += [[5.0, "following_path", 0, None, None, None, None, None, None, None, None, None,
              None, None]]
    run_writer(
        tree, "t5_tolerance_010", "20260101_000030", parameter_value="0.10",
        metrics={"waypoint_errors_m": [0.02, 0.03]}, telemetry=rows,
    )
    run_writer(
        tree, "t2_route", "20260101_000031", telemetry=rows,
    )
    run_writer(
        tree, "e2_lidar_loss", "20260101_000032", expected_outcome="safe_abort",
        final_state="failed", safety_outcome={"fault_at_s": 3.0},
        telemetry=telemetry_rows([(0.0, 0.0)], start_time=1.0),
    )
    created = experiment_report.build_report(tree)
    assert tree / "emergency_timeline.png" in created
    runs = run_data.load_runs(tree)
    profile = run_data.runs_of(runs, "t2_route")[-1]
    assert len(run_data.trajectory(profile)) == 5
    assert len(run_data.trajectory(profile, ("replanning",))) == 2
    assert run_data.nearest_box_distance((0.0, 0.0), []) is None
    t4 = run_data.runs_of(runs, "t4_dynamic_obstacle")[0]
    t4.summary["obstacles"] = [{"center_world": [6.6, 1.25], "center_map": None, "size": None}]
    assert note_tables.distance_at_spawn(t4) is None
    t4.summary["obstacles"] = [{"name": "unplaced"}]
    assert note_tables.obstacle_world(t4) is None
    assert note_tables.summary_key(t4)[1] == "Т4"
