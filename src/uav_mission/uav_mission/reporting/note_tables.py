from collections import OrderedDict
from statistics import mean
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from ..core.run_report import EMERGENCY_GROUP, NOMINAL_GROUP, numeric
from .run_data import (
    RunData,
    box_distance,
    plan_clearance,
    runs_of,
    time_speed_below,
    trajectory_clearance,
)

SCENARIO_TITLES = OrderedDict(
    [
        ("t1_readiness", "Т1"),
        ("t2_route", "Т2"),
        ("t3_static_obstacle", "Т3"),
        ("t4_dynamic_obstacle", "Т4"),
        ("t5_tolerance_010", "Т5 0,10"),
        ("t5_tolerance_020", "Т5 0,20"),
        ("t5_tolerance_040", "Т5 0,40"),
        ("e1_no_path", "А1 шляху немає"),
        ("e2_lidar_loss", "А2 втрата LiDAR"),
        ("e3_critical_distance", "А3 критична відстань"),
    ]
)
DASH = "-"
STOPPED_SPEED = 0.1


def fmt(value: Any, digits: int = 2) -> str:
    number = numeric(value)
    if number is None:
        return DASH
    return f"{number:.{digits}f}".replace(".", ",")


def fmt_range(values: Sequence[float], digits: int) -> str:
    if not values:
        return DASH
    if len(values) == 1:
        return fmt(values[0], digits)
    return f"{fmt(mean(values), digits)} [{fmt(min(values), digits)}..{fmt(max(values), digits)}]"


def markdown_table(header: Sequence[str], rows: Sequence[Sequence[str]]) -> str:
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines.extend("| " + " | ".join(str(cell) for cell in row) + " |" for row in rows)
    return "\n".join(lines)


def scenario_title(scenario: str) -> str:
    return SCENARIO_TITLES.get(scenario, scenario)


def errors_text(run: RunData) -> str:
    errors = run.metrics.get("waypoint_errors_m") or []
    return " / ".join(fmt(error, 3) for error in errors) if errors else DASH


def obstacle_world(run: RunData) -> Optional[Tuple[float, float]]:
    obstacles = run.summary.get("obstacles") or []
    if not obstacles or not obstacles[0].get("center_world"):
        return None
    x, y = obstacles[0]["center_world"]
    return float(x), float(y)


def point_text(point: Optional[Sequence[float]]) -> str:
    if point is None:
        return DASH
    return f"({fmt(point[0], 2)}; {fmt(point[1], 2)})"


def clearance_text(run: RunData) -> str:
    return " / ".join(
        (
            fmt(plan_clearance(run), 3),
            fmt(trajectory_clearance(run), 3),
            fmt(run.metrics.get("min_obstacle_distance_m"), 3),
        )
    )


def t1_table(runs: Sequence[RunData]) -> str:
    rows = []
    for run in runs:
        checks = run.summary.get("readiness") or {}
        rows.append(
            [
                run.run_id,
                f"{sum(1 for value in checks.values() if value)} з {len(checks)}",
                fmt(run.event_time("readiness"), 1),
                fmt(run.event_time("route_loaded"), 1),
                str(run.summary.get("final_state")),
            ]
        )
    header = ["Запуск", "Перевірок пройдено", "Готовність тем, сервісів, TF, с",
              "Pre-arm пройдено, с", "Результат"]
    return markdown_table(header, rows)


def t2_table(runs: Sequence[RunData]) -> str:
    rows = []
    for run in runs:
        metrics = run.metrics
        rows.append(
            [
                run.run_id,
                errors_text(run),
                fmt(metrics.get("waypoint_error_mean_m"), 3),
                fmt(metrics.get("mission_duration_s"), 1),
                fmt(metrics.get("planned_path_length_m"), 2),
                fmt(metrics.get("travelled_distance_m"), 2),
                fmt(metrics.get("planning_time_mean_ms"), 1),
                str(metrics.get("expanded_cells")),
                fmt(metrics.get("min_obstacle_distance_m"), 3),
            ]
        )
    header = ["Запуск", "e P1..P5, м", "e сер., м", "Тривалість, с", "Довжина плану, м",
              "Пройдено, м", "Час план. сер., мс", "Клітин", "Мін. відст. LiDAR, м"]
    return markdown_table(header, rows)


def initial_plan(run: RunData, leg: int) -> Optional[Dict[str, Any]]:
    for plan in run.summary.get("plans") or []:
        if plan.get("leg") == leg and not plan.get("is_replan"):
            return plan
    return None


def t3_table(runs: Sequence[RunData]) -> str:
    rows = []
    for run in runs:
        plan = initial_plan(run, 1) or {}
        rows.append(
            [
                run.run_id,
                f"{fmt(plan.get('planned_length_m'), 2)} / {plan.get('expanded_cells', DASH)}"
                f" / {plan.get('turns', DASH)}",
                errors_text(run),
                fmt(run.metrics.get("mission_duration_s"), 1),
                fmt(run.metrics.get("travelled_distance_m"), 2),
                clearance_text(run),
            ]
        )
    header = ["Запуск", "Ділянка P1->P2: м / клітин / поворотів", "e P1..P5, м",
              "Тривалість, с", "Пройдено, м", "До перешкоди: план / траєкторія / LiDAR, м"]
    return markdown_table(header, rows)


def replan_event(run: RunData) -> Optional[Dict[str, Any]]:
    return run.first_event("path_published", is_replan=True)


def detection_time(run: RunData) -> Optional[float]:
    times = [
        numeric(event.get("time_s"))
        for event in run.events
        if event.get("source") == "planner"
        and event.get("event") in ("path_blocked", "replanning")
    ]
    times = [value for value in times if value is not None]
    return min(times) if times else None


def escape_text(run: RunData) -> str:
    escape = run.first_event("safety_margin_escape")
    if escape is None:
        return "ні"
    clearance = fmt(escape.get("start_clearance_m"), 2)
    return f"так: {clearance} м -> +{fmt(escape.get('escape_length_m'), 2)} м"


def distance_at_spawn(run: RunData) -> Optional[float]:
    event = run.first_event("obstacle_spawned")
    obstacles = run.summary.get("obstacles") or []
    if event is None or not event.get("drone_map") or not obstacles:
        return None
    first = obstacles[0]
    if not first.get("center_map") or not first.get("size"):
        return None
    return box_distance(tuple(event["drone_map"]), tuple(first["center_map"]), first["size"])


def t4_table(runs: Sequence[RunData]) -> str:
    rows = []
    for run in runs:
        detected = detection_time(run)
        replan = replan_event(run) or {}
        rows.append(
            [
                run.run_id,
                point_text(obstacle_world(run)),
                fmt(run.event_time("obstacle_spawned"), 2),
                fmt(distance_at_spawn(run), 2),
                fmt(detected, 2),
                fmt(time_speed_below(run, detected, STOPPED_SPEED), 1),
                fmt(replan.get("time_s"), 2),
                f"{fmt(replan.get('planned_length_m'), 2)} / {replan.get('expanded_cells', DASH)}"
                f" / {fmt(replan.get('planning_time_ms'), 1)}",
                escape_text(run),
                fmt(run.metrics.get("mission_duration_s"), 1),
                clearance_text(run),
            ]
        )
    header = ["Запуск", "Перешкода (світ)", "Поява, с", "Відстань при появі, м", "Виявлено, с",
              "Швидкість < 0,1 м/с, с", "Новий шлях, с", "Новий шлях: м / клітин / мс",
              "Відхід із зони відступу",
              "Тривалість, с", "До перешкоди: план / траєкторія / LiDAR, м"]
    return markdown_table(header, rows)


def metric_values(runs: Sequence[RunData], key: str) -> List[float]:
    values = [numeric(run.metrics.get(key)) for run in runs]
    return [value for value in values if value is not None]


def t5_table(groups: Dict[str, List[RunData]]) -> str:
    rows = []
    for value, runs in groups.items():
        rows.append(
            [
                fmt(value, 2),
                f"{sum(1 for run in runs if run.metrics.get('success'))} з {len(runs)}",
                fmt_range(metric_values(runs, "waypoint_error_mean_m"), 3),
                fmt(max(metric_values(runs, "waypoint_error_max_m"), default=None), 3),
                fmt_range(metric_values(runs, "mission_duration_s"), 1),
                fmt(mean(metric_values(runs, "planned_path_length_m")), 2),
                fmt(mean(metric_values(runs, "travelled_distance_m")), 2),
                fmt(mean(metric_values(runs, "planning_time_mean_ms")), 1),
                fmt(mean(metric_values(runs, "expanded_cells")), 0),
                fmt(mean(metric_values(runs, "replans")), 0),
                fmt(min(metric_values(runs, "min_obstacle_distance_m"), default=None), 3),
            ]
        )
    header = ["Допуск, м", "Успішних", "e сер., м", "e макс., м", "Тривалість, с",
              "Довжина плану, м", "Пройдено, м", "Час план. сер., мс", "Клітин", "Перебуд.",
              "Мін. відст., м"]
    return markdown_table(header, rows)


def t5_point_table(groups: Dict[str, List[RunData]]) -> str:
    rows = []
    count = max(
        (len(run.metrics.get("waypoint_errors_m") or []) for runs in groups.values()
         for run in runs),
        default=0,
    )
    for value, runs in groups.items():
        cells = [fmt(value, 2)]
        for index in range(count):
            values = [
                run.metrics["waypoint_errors_m"][index]
                for run in runs
                if len(run.metrics.get("waypoint_errors_m") or []) > index
            ]
            cells.append(fmt_range(values, 3))
        rows.append(cells)
    return markdown_table(["Допуск, м"] + [f"P{index + 1}" for index in range(count)], rows)


def t5_groups(runs: Sequence[RunData]) -> Dict[str, List[RunData]]:
    groups: Dict[str, List[RunData]] = {}
    for run in runs:
        if run.scenario.startswith("t5_"):
            groups.setdefault(str(run.summary.get("parameter_value")), []).append(run)
    return dict(sorted(groups.items(), key=lambda item: float(item[0])))


def summary_key(run: RunData) -> Tuple[int, str, str]:
    order = list(SCENARIO_TITLES).index(run.scenario) if run.scenario in SCENARIO_TITLES else 99
    title = scenario_title(run.scenario)
    location = obstacle_world(run)
    if run.scenario == "t4_dynamic_obstacle" and location is not None:
        title = f"{title} {point_text(location)}"
    return order, title, run.scenario


def summary_table(runs: Sequence[RunData]) -> str:
    groups: Dict[Tuple[int, str, str], List[RunData]] = {}
    for run in runs:
        if run.group == NOMINAL_GROUP:
            groups.setdefault(summary_key(run), []).append(run)
    rows = []
    for (_, title, _), items in sorted(groups.items()):
        flights = [run for run in items if run.summary.get("flight_performed")]

        def average(key: str, digits: int, values: Callable = mean) -> str:
            numbers = metric_values(flights, key)
            return fmt(values(numbers), digits) if numbers else DASH

        rows.append(
            [
                title,
                f"{len(items)} / {sum(1 for run in items if run.metrics.get('success'))}",
                fmt_range(metric_values(flights, "mission_duration_s"), 1),
                average("planned_path_length_m", 2),
                average("travelled_distance_m", 2),
                average("planning_time_mean_ms", 1),
                average("expanded_cells", 0),
                average("replans", 0),
                average("min_obstacle_distance_m", 3, min),
                average("waypoint_error_mean_m", 3),
                average("waypoint_error_max_m", 3, max),
            ]
        )
    header = ["Сценарій", "Прогонів / успішних", "Тривалість, с (сер. [мін..макс])",
              "Запл. довжина, м", "Пройдено, м", "t план., мс", "Клітин", "Перебуд.",
              "Мін. відст. LiDAR, м", "e сер., м", "e макс., м"]
    return markdown_table(header, rows)


def emergency_table(runs: Sequence[RunData]) -> str:
    rows = []
    for run in sorted(runs, key=lambda item: (summary_key(item), item.run_id)):
        if run.group != EMERGENCY_GROUP:
            continue
        outcome = run.summary.get("safety_outcome") or {}
        commands = run.summary.get("velocity_commands") or {}
        rows.append(
            [
                scenario_title(run.scenario),
                run.run_id,
                fmt(outcome.get("fault_at_s"), 2),
                fmt(outcome.get("path_blocked_at_s"), 2),
                fmt(outcome.get("no_path_at_s"), 2),
                fmt(outcome.get("critical_at_s"), 2),
                fmt(outcome.get("failsafe_at_s"), 2),
                fmt(outcome.get("fault_to_failsafe_s"), 2),
                fmt(outcome.get("landing_completed_at_s"), 2),
                str(run.summary.get("final_state")),
                str(commands.get("horizontal_commands_after_stop", DASH)),
                "так" if run.summary.get("expectation_met") else "ні",
            ]
        )
    header = ["Сценарій", "Запуск", "Збій, с", "Блокування шляху, с", "Шляху немає, с",
              "Критичний рівень, с", "Аварійна посадка, с", "Збій -> посадка, с",
              "Посадку підтверджено, с", "Кінцевий стан", "Горизонт. команд після",
              "Безпечне завершення"]
    return markdown_table(header, rows)


def emergency_reasons(runs: Sequence[RunData]) -> str:
    rows = []
    for run in runs:
        if run.group != EMERGENCY_GROUP:
            continue
        outcome = run.summary.get("safety_outcome") or {}
        rows.append(
            [scenario_title(run.scenario), run.run_id, str(outcome.get("failsafe_reason"))]
        )
    return markdown_table(["Сценарій", "Запуск", "Причина аварійної посадки (журнал)"], rows)


def report_markdown(runs: Sequence[RunData]) -> str:
    sections = [("Зведення (штатні сценарії)", summary_table(runs))]
    for scenario, builder in (
        ("t1_readiness", t1_table),
        ("t2_route", t2_table),
        ("t3_static_obstacle", t3_table),
        ("t4_dynamic_obstacle", t4_table),
    ):
        selected = runs_of(runs, scenario)
        if selected:
            sections.append((scenario_title(scenario), builder(selected)))
    groups = {
        value: sorted(items, key=lambda run: run.run_id)
        for value, items in t5_groups(runs).items()
    }
    if groups:
        sections.append(("Т5", t5_table(groups)))
        sections.append(("Т5: похибка в точках, сер. [мін..макс], м", t5_point_table(groups)))
    if any(run.group == EMERGENCY_GROUP for run in runs):
        sections.append(("Аварійні сценарії", emergency_table(runs)))
        sections.append(("Аварійні сценарії: причини", emergency_reasons(runs)))
    return "\n\n".join(f"## {title}\n\n{table}" for title, table in sections) + "\n"
