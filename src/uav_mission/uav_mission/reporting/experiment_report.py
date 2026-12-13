import argparse
import csv
import os
from collections import defaultdict
from pathlib import Path
from statistics import mean
from typing import Dict, List, Optional, Sequence

from matplotlib.figure import Figure

from ..core.run_report import (
    NOMINAL_GROUP,
    TELEMETRY_FILE,
    load_summaries,
    numeric,
    run_group,
    table_row,
    write_table,
)
from .flight_plots import (
    most_common_location_latest,
    plot_emergency_timeline,
    plot_obstacle_clearance,
)
from .note_tables import obstacle_world, point_text, report_markdown, scenario_title
from .run_data import RunData, load_runs, read_telemetry, runs_of
from .style import (
    SERIES_COLORS,
    STATE_SHADE,
    TEXT_PRIMARY,
    TEXT_SECONDARY,
    style_axes,
)

T5_PREFIX = "t5_"
T5_COLUMNS = (
    "parameter_value",
    "runs",
    "success_runs",
    "planned_path_length_m",
    "travelled_distance_m",
    "planning_time_mean_ms",
    "expanded_cells",
    "replans",
    "mission_duration_s",
    "min_obstacle_distance_m",
    "waypoint_error_mean_m",
    "waypoint_error_max_m",
)


def t5_groups(summaries: Sequence[dict]) -> Dict[str, List[dict]]:
    groups: Dict[str, List[dict]] = defaultdict(list)
    for summary in summaries:
        nominal = run_group(summary) == NOMINAL_GROUP
        if nominal and str(summary.get("scenario", "")).startswith(T5_PREFIX):
            groups[str(summary.get("parameter_value"))].append(summary)
    return dict(sorted(groups.items(), key=lambda item: float(item[0])))


def t5_table(groups: Dict[str, List[dict]]) -> List[dict]:
    rows = []
    for value, runs in groups.items():
        row = {"parameter_value": value, "runs": len(runs)}
        row["success_runs"] = sum(1 for run in runs if run["metrics"].get("success"))
        for column in T5_COLUMNS[3:]:
            numbers = [numeric(run["metrics"].get(column)) for run in runs]
            numbers = [number for number in numbers if number is not None]
            row[column] = round(mean(numbers), 4) if numbers else None
        rows.append(row)
    return rows


def write_rows(path: Path, columns: Sequence[str], rows: Sequence[dict]) -> Path:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(columns))
        writer.writeheader()
        for row in rows:
            writer.writerow({column: row.get(column) for column in columns})
    return path


def plot_waypoint_errors(groups: Dict[str, List[dict]], output: Path) -> Path:
    figure = Figure(figsize=(8.5, 4.6))
    axes = figure.subplots()
    count = max(
        len(run["metrics"]["waypoint_errors_m"]) for runs in groups.values() for run in runs
    )
    width = 0.8 / len(groups)
    for slot, (value, runs) in enumerate(groups.items()):
        color = SERIES_COLORS[slot % len(SERIES_COLORS)]
        per_point = [
            [
                run["metrics"]["waypoint_errors_m"][index]
                for run in runs
                if len(run["metrics"]["waypoint_errors_m"]) > index
            ]
            for index in range(count)
        ]
        positions = [index + (slot - (len(groups) - 1) / 2) * width for index in range(count)]
        heights = [mean(values) if values else 0.0 for values in per_point]
        axes.bar(
            positions,
            heights,
            width=width * 0.92,
            color=color,
            label=f"допуск {value} м",
            zorder=2,
        )
        for position, values in zip(positions, per_point):
            if len(values) > 1:
                axes.plot(
                    [position] * len(values),
                    values,
                    "o",
                    color=TEXT_PRIMARY,
                    markersize=3,
                    zorder=3,
                )
        axes.axhline(float(value), color=color, linestyle="--", linewidth=1.2, zorder=1)
        axes.annotate(
            f"допуск {value}",
            (count - 0.5, float(value)),
            textcoords="offset points",
            xytext=(4, 2),
            color=TEXT_SECONDARY,
            fontsize=8,
        )
    axes.set_xticks(range(count))
    axes.set_xticklabels([f"P{index + 1}" for index in range(count)])
    axes.set_ylabel("похибка досягнення точки e, м", color=TEXT_PRIMARY)
    axes.set_title("Т5: похибка в кожній точці маршруту R03", color=TEXT_PRIMARY)
    style_axes(axes)
    axes.legend(frameon=False, fontsize=9, loc="upper left")
    figure.tight_layout()
    figure.savefig(output, dpi=150)
    return output


def plot_t5_metrics(groups: Dict[str, List[dict]], output: Path) -> Path:
    panels = (
        ("waypoint_error_mean_m", "середня похибка точки, м", "{:.3f}"),
        ("mission_duration_s", "тривалість місії, с", "{:.1f}"),
        ("travelled_distance_m", "пройдена відстань, м", "{:.2f}"),
    )
    labels = list(groups)
    figure = Figure(figsize=(11, 3.8))
    axes_row = figure.subplots(1, len(panels))
    for axes, (key, title, pattern) in zip(axes_row, panels):
        values = []
        for runs in groups.values():
            numbers = [numeric(run["metrics"].get(key)) for run in runs]
            numbers = [number for number in numbers if number is not None]
            values.append(mean(numbers) if numbers else 0.0)
            positions = [labels.index(str(runs[0].get("parameter_value")))] * len(numbers)
            if len(numbers) > 1:
                axes.plot(positions, numbers, "o", color=TEXT_PRIMARY, markersize=3, zorder=3)
        bars = axes.bar(range(len(labels)), values, width=0.6, color=SERIES_COLORS[0], zorder=2)
        for bar, value in zip(bars, values):
            axes.annotate(
                pattern.format(value),
                (bar.get_x() + bar.get_width() / 2, value),
                textcoords="offset points",
                xytext=(0, 3),
                ha="center",
                fontsize=9,
                color=TEXT_PRIMARY,
            )
        axes.set_xticks(range(len(labels)))
        axes.set_xticklabels([f"{label} м" for label in labels])
        axes.set_xlabel("допустима помилка", color=TEXT_PRIMARY)
        axes.set_title(title, color=TEXT_PRIMARY, fontsize=10)
        axes.set_ylim(0, max(values) * 1.18 if values and max(values) > 0 else 1)
        style_axes(axes)
    figure.suptitle("Т5: вплив допустимої помилки досягнення точки", color=TEXT_PRIMARY)
    figure.tight_layout()
    figure.savefig(output, dpi=150)
    return output


def state_spans(times: Sequence[float], states: Sequence[str], wanted: Sequence[str]):
    spans = []
    start = None
    for time_value, state in zip(times, states):
        if state in wanted and start is None:
            start = (time_value, state)
        elif state not in wanted and start is not None:
            spans.append((start[0], time_value, start[1]))
            start = None
    if start is not None:
        spans.append((start[0], times[-1], start[1]))
    return spans


def plot_speed_profile(run_directory: Path, title: str, speed_limit: float, output: Path) -> Path:
    rows = read_telemetry(run_directory / TELEMETRY_FILE)
    ground = ("", "waiting_for_system", "prearm_check", "ready")
    flight = [row for row in rows if row["state"] not in ground]
    times = [float(row["time_s"]) for row in flight]
    states = [row["state"] for row in flight]
    actual = [numeric(row["speed_actual"]) or 0.0 for row in flight]
    commanded = [
        ((numeric(row["vx_command"]) or 0.0) ** 2 + (numeric(row["vy_command"]) or 0.0) ** 2)
        ** 0.5
        for row in flight
    ]
    figure = Figure(figsize=(9, 4))
    axes = figure.subplots()
    for begin, end, state in state_spans(times, states, ("replanning", "holding_at_waypoint")):
        replanning = state == "replanning"
        axes.axvspan(
            begin,
            end,
            facecolor=STATE_SHADE,
            edgecolor=TEXT_SECONDARY if replanning else STATE_SHADE,
            hatch="///" if replanning else None,
            linewidth=0.0,
            zorder=0,
        )
        if replanning:
            axes.annotate(
                "перебудова",
                ((begin + end) / 2, speed_limit * 1.1),
                ha="center",
                fontsize=8,
                color=TEXT_PRIMARY,
            )
    axes.plot(
        times,
        commanded,
        color=SERIES_COLORS[1],
        linewidth=1.5,
        linestyle="--",
        label="командна (горизонтальна)",
        zorder=2,
    )
    axes.plot(
        times, actual, color=SERIES_COLORS[0], linewidth=2, label="фактична (Gazebo)", zorder=3
    )
    axes.axhline(speed_limit, color=TEXT_SECONDARY, linestyle=":", linewidth=1)
    axes.annotate(
        f"гранична {speed_limit} м/с",
        (times[-1], speed_limit),
        ha="right",
        textcoords="offset points",
        xytext=(0, 4),
        color=TEXT_SECONDARY,
        fontsize=8,
    )
    axes.set_xlabel("час симуляції від старту вузлів, с", color=TEXT_PRIMARY)
    axes.set_ylabel("горизонтальна швидкість, м/с", color=TEXT_PRIMARY)
    axes.set_title(title + " (сірі смуги - утримання в точці)", color=TEXT_PRIMARY, fontsize=10)
    axes.set_ylim(0, speed_limit * 1.45)
    style_axes(axes)
    axes.legend(frameon=False, fontsize=9, loc="upper center", ncol=2)
    figure.tight_layout()
    figure.savefig(output, dpi=150)
    return output


def speed_profile_run(runs: Sequence[RunData], scenario: str) -> Optional[RunData]:
    candidates = [
        run for run in runs_of(runs, scenario) if (run.directory / TELEMETRY_FILE).exists()
    ]
    return most_common_location_latest(candidates, obstacle_world)


def obstacle_title(run: RunData) -> str:
    location = obstacle_world(run)
    title = scenario_title(run.scenario)
    return title if location is None else f"{title} {point_text(location)}"


def margin_escape_run(runs: Sequence[RunData]) -> Optional[RunData]:
    escapes = [
        run
        for run in runs_of(runs, "t4_dynamic_obstacle")
        if (run.summary.get("safety_outcome") or {}).get("margin_escapes")
        and (run.directory / TELEMETRY_FILE).exists()
    ]
    return escapes[-1] if escapes else None


def emergency_runs(runs: Sequence[RunData]) -> List[RunData]:
    latest = {}
    for run in sorted(runs, key=lambda item: item.run_id):
        if run.group != NOMINAL_GROUP:
            latest[run.scenario] = run
    return [latest[scenario] for scenario in sorted(latest)]


def build_report(root: Path) -> List[Path]:
    root = Path(root)
    summaries = load_summaries(root)
    runs = load_runs(root)
    created = [write_table(root / "summary_all_runs.csv", [table_row(item) for item in summaries])]
    groups = t5_groups(summaries)
    if groups:
        created.append(write_rows(root / "t5_tolerance_table.csv", T5_COLUMNS, t5_table(groups)))
        created.append(plot_waypoint_errors(groups, root / "t5_waypoint_errors.png"))
        created.append(plot_t5_metrics(groups, root / "t5_metrics.png"))
    for scenario in ("t2_route", "t4_dynamic_obstacle"):
        run = speed_profile_run(runs, scenario)
        if run is None:
            continue
        limit = float(run.summary["parameters"]["motion.speed_limit"])
        title = f"{scenario_title(scenario)}: профіль швидкості ({run.run_id})"
        created.append(
            plot_speed_profile(run.directory, title, limit, root / f"{scenario}_speed.png")
        )
    clearance_panels = []
    for scenario in ("t3_static_obstacle", "t4_dynamic_obstacle"):
        run = speed_profile_run(runs, scenario)
        if run is not None:
            clearance_panels.append((obstacle_title(run), run))
    escape = margin_escape_run(runs)
    if escape is not None and all(escape is not run for _, run in clearance_panels):
        clearance_panels.append((f"{obstacle_title(escape)}, відхід із зони відступу", escape))
    if clearance_panels:
        parameters = clearance_panels[0][1].summary["parameters"]
        created.append(
            plot_obstacle_clearance(
                clearance_panels,
                float(parameters["planning.safety_margin"]),
                float(parameters["safety.critical_distance"]),
                root / "obstacle_clearance.png",
            )
        )
    emergencies = emergency_runs(runs)
    if emergencies:
        created.append(plot_emergency_timeline(emergencies, root / "emergency_timeline.png"))
    tables = root / "report_tables.md"
    tables.write_text(report_markdown(runs), encoding="utf-8")
    created.append(tables)
    return created


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Build experiment tables and plots")
    parser.add_argument(
        "--experiments",
        default=os.environ.get("UAV_EXPERIMENTS_DIR", "experiments"),
        help="directory with <scenario>/<run>/summary.json",
    )
    options = parser.parse_args(argv)
    for path in build_report(Path(options.experiments)):
        print(path)
    return 0
