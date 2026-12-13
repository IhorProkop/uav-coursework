from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence, Tuple

from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
import numpy as np

from ..core.geometry import Point
from ..core.grid_map import GridMap


def map_image(grid_map: GridMap) -> np.ndarray:
    image = np.ones(grid_map.data.shape)
    image[grid_map.unknown_mask()] = 0.75
    image[grid_map.occupied_mask()] = 0.0
    return image


def draw_route(
    output: Path,
    grid_map: Optional[GridMap],
    plans: Sequence[Mapping],
    trajectory: Sequence[Point],
    targets: Sequence[Point],
    obstacles: Iterable[Tuple[Point, Point]],
    title: str,
) -> Path:
    figure = Figure(figsize=(9, 6.5))
    axes = figure.subplots()
    if grid_map is not None:
        extent = [
            grid_map.origin_x,
            grid_map.origin_x + grid_map.width * grid_map.resolution,
            grid_map.origin_y,
            grid_map.origin_y + grid_map.height * grid_map.resolution,
        ]
        axes.imshow(
            map_image(grid_map), cmap="gray", origin="lower", extent=extent, vmin=0, vmax=1
        )
    for center, size in obstacles:
        axes.add_patch(
            Rectangle(
                (center[0] - size[0] / 2, center[1] - size[1] / 2),
                size[0],
                size[1],
                facecolor="none",
                edgecolor="tab:orange",
                linewidth=2.0,
                label="перешкода (задана)",
            )
        )
    initial_label, replan_label = "запланований шлях", "перебудований шлях"
    for plan in plans:
        points = plan.get("points") or []
        if len(points) < 2:
            continue
        xs, ys = zip(*points)
        if plan.get("is_replan"):
            axes.plot(xs, ys, "--", color="tab:red", linewidth=1.8, label=replan_label)
            replan_label = None
        else:
            axes.plot(xs, ys, "-", color="tab:blue", linewidth=1.5, label=initial_label)
            initial_label = None
    if trajectory:
        xs, ys = zip(*trajectory)
        axes.plot(xs, ys, color="tab:green", linewidth=1.0, alpha=0.8, label="фактична траєкторія")
        axes.plot(xs[0], ys[0], "o", color="tab:green", markersize=7, label="старт")
    for index, target in enumerate(targets, start=1):
        axes.plot(target[0], target[1], "x", color="black", markersize=9)
        axes.annotate(f"P{index}", target, textcoords="offset points", xytext=(6, 6))
    handles, labels = axes.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    axes.legend(unique.values(), unique.keys(), loc="upper right", fontsize=8)
    axes.set_xlabel("x у системі map, м")
    axes.set_ylabel("y у системі map, м")
    axes.set_title(title)
    axes.set_aspect("equal")
    axes.grid(alpha=0.3)
    figure.tight_layout()
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=130)
    return output
