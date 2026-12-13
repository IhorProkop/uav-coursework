from pathlib import Path
from typing import Optional, Sequence, Tuple

from matplotlib.figure import Figure

from ..core.run_report import numeric
from .note_tables import scenario_title
from .run_data import RunData, clearance_series, horizontal_speed, lidar_series
from .style import SERIES_COLORS, TEXT_PRIMARY, TEXT_SECONDARY, style_axes

GROUND_STATES = ("", "waiting_for_system", "prearm_check", "ready")


def annotate_level(axes, level: float, text: str, x_position: float) -> None:
    axes.axhline(level, color=TEXT_SECONDARY, linestyle=":", linewidth=1)
    axes.annotate(
        text,
        (x_position, level),
        textcoords="offset points",
        xytext=(0, 3),
        ha="right",
        fontsize=8,
        color=TEXT_SECONDARY,
    )


def plot_obstacle_clearance(
    panels: Sequence[Tuple[str, RunData]], margin: float, critical: float, output: Path
) -> Path:
    figure = Figure(figsize=(11, 4))
    axes_row = figure.subplots(1, len(panels), squeeze=False)[0]
    for axes, (title, run) in zip(axes_row, panels):
        trajectory = clearance_series(run)
        lidar = lidar_series(run)
        if trajectory:
            times, values = zip(*trajectory)
            axes.plot(
                times, values, color=SERIES_COLORS[0], linewidth=2,
                label="центр дрона - поверхня перешкоди (траєкторія)",
            )
        if lidar:
            times, values = zip(*lidar)
            axes.plot(
                times, values, color=SERIES_COLORS[1], linewidth=1.5, linestyle="--",
                label="мінімум LiDAR (усі перешкоди і стіни)",
            )
        end = max([time for time, _ in trajectory + lidar], default=1.0)
        annotate_level(axes, margin, f"відступ {margin:.1f} м".replace(".", ","), end)
        annotate_level(axes, critical, f"критична {critical:.1f} м".replace(".", ","), end)
        axes.set_ylim(0, 2.0)
        axes.set_xlabel("час симуляції від старту вузлів, с", color=TEXT_PRIMARY)
        axes.set_ylabel("відстань, м", color=TEXT_PRIMARY)
        axes.set_title(f"{title}\n{run.run_id}", color=TEXT_PRIMARY, fontsize=10)
        style_axes(axes)
    add_figure_legend(figure, axes_row)
    figure.savefig(output, dpi=150)
    return output


def add_figure_legend(figure, axes_list) -> None:
    handles, labels = [], []
    for axes in axes_list:
        for handle, label in zip(*axes.get_legend_handles_labels()):
            if label not in labels:
                handles.append(handle)
                labels.append(label)
    figure.tight_layout(rect=(0, 0.1, 1, 1))
    figure.legend(
        handles, labels, loc="lower center", ncol=len(labels), frameon=False, fontsize=9
    )


EVENT_STYLES = (
    ("fault_at_s", "збій", ":", TEXT_PRIMARY),
    ("failsafe_at_s", "аварійна посадка (LAND)", "--", TEXT_PRIMARY),
    ("landing_completed_at_s", "посадку підтверджено", "-.", TEXT_SECONDARY),
)


def event_marks(run: RunData):
    outcome = run.summary.get("safety_outcome") or {}
    return [
        (numeric(outcome.get(key)), label, style, color)
        for key, label, style, color in EVENT_STYLES
    ]


def flight_rows(run: RunData):
    return [row for row in run.telemetry if row.get("state") not in GROUND_STATES]


def plot_emergency_timeline(runs: Sequence[RunData], output: Path) -> Path:
    figure = Figure(figsize=(4.2 * len(runs), 6))
    grid = figure.subplots(2, len(runs), squeeze=False)
    for column, run in enumerate(runs):
        rows = flight_rows(run)
        times = [numeric(row["time_s"]) for row in rows]
        speed_axes, height_axes = grid[0][column], grid[1][column]
        speed_axes.plot(
            times, [horizontal_speed(row, "command") for row in rows],
            color=SERIES_COLORS[1], linewidth=1.5, linestyle="--", label="командна",
        )
        speed_axes.plot(
            times, [horizontal_speed(row, "actual") for row in rows],
            color=SERIES_COLORS[0], linewidth=2, label="фактична",
        )
        heights = [numeric(row.get("height")) for row in rows]
        height_axes.plot(
            [time for time, height in zip(times, heights) if height is not None],
            [height for height in heights if height is not None],
            color=SERIES_COLORS[0], linewidth=2,
        )
        for axes in (speed_axes, height_axes):
            for moment, label, style, color in event_marks(run):
                if moment is None:
                    continue
                axes.axvline(
                    moment, color=color, linestyle=style, linewidth=1.2,
                    label=label if axes is speed_axes else None,
                )
            style_axes(axes)
        speed_axes.set_ylim(0, 0.7)
        height_axes.set_ylim(0, 1.8)
        speed_axes.set_title(
            f"{scenario_title(run.scenario)}\n{run.run_id}", color=TEXT_PRIMARY, fontsize=10
        )
        height_axes.set_xlabel("час симуляції від старту вузлів, с", color=TEXT_PRIMARY)
        if column == 0:
            speed_axes.set_ylabel("горизонт. швидкість, м/с", color=TEXT_PRIMARY)
            height_axes.set_ylabel("висота, м", color=TEXT_PRIMARY)
    add_figure_legend(figure, [grid[0][0]])
    figure.savefig(output, dpi=150)
    return output


def most_common_location_latest(runs: Sequence[RunData], location) -> Optional[RunData]:
    if not runs:
        return None
    keys = [location(run) for run in runs]
    common = max(sorted(set(keys), key=str), key=keys.count)
    return [run for run, key in zip(runs, keys) if key == common][-1]
