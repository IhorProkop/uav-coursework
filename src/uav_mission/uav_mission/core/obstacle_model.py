from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .run_report import safe_name


@dataclass(frozen=True)
class BoxObstacle:
    name: str
    x: float
    y: float
    size: Tuple[float, float, float]

    def __post_init__(self):
        if len(self.size) != 3 or min(self.size) <= 0.0:
            raise ValueError("obstacle size needs three positive dimensions")
        safe_name(self.name)


def box_sdf(obstacle: BoxObstacle) -> str:
    sx, sy, sz = obstacle.size
    geometry = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
    return (
        '<?xml version="1.0"?><sdf version="1.9">'
        f'<model name="{safe_name(obstacle.name)}"><static>true</static>'
        f"<pose>{obstacle.x} {obstacle.y} {sz / 2.0} 0 0 0</pose>"
        '<link name="link">'
        f'<collision name="collision">{geometry}</collision>'
        f'<visual name="visual">{geometry}'
        "<material><ambient>0.9 0.4 0.1 1</ambient><diffuse>0.9 0.4 0.1 1</diffuse></material>"
        "</visual></link></model></sdf>"
    )


def spawn_command(world: str, obstacle: BoxObstacle, timeout_ms: int) -> List[str]:
    return [
        "gz",
        "service",
        "-s",
        f"/world/{safe_name(world)}/create",
        "--reqtype",
        "gz.msgs.EntityFactory",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        str(int(timeout_ms)),
        "--req",
        f"sdf: '{box_sdf(obstacle)}'",
    ]


def remove_command(world: str, name: str, timeout_ms: int) -> List[str]:
    return [
        "gz",
        "service",
        "-s",
        f"/world/{safe_name(world)}/remove",
        "--reqtype",
        "gz.msgs.Entity",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        str(int(timeout_ms)),
        "--req",
        f'name: "{safe_name(name)}" type: MODEL',
    ]


def service_succeeded(output: str) -> bool:
    return "data: true" in output


def obstacles_from_lists(
    prefix: str, xs: Sequence[float], ys: Sequence[float], size: Sequence[float]
) -> List[BoxObstacle]:
    if len(xs) != len(ys):
        raise ValueError("obstacle x and y lists must have the same length")
    return [
        BoxObstacle(f"{prefix}_{index}", float(x), float(y), tuple(float(v) for v in size))
        for index, (x, y) in enumerate(zip(xs, ys))
    ]


PLACEMENT_WORLD = "world"
PLACEMENT_RELATIVE = "relative_to_drone"
PLACEMENTS = (PLACEMENT_WORLD, PLACEMENT_RELATIVE)


def placed_obstacle(
    obstacle: BoxObstacle, placement: str, drone_world: Optional[Tuple[float, float]]
) -> Optional[BoxObstacle]:
    if placement == PLACEMENT_WORLD:
        return obstacle
    if placement != PLACEMENT_RELATIVE:
        raise ValueError(f"unknown obstacle placement '{placement}'")
    if drone_world is None:
        return None
    return BoxObstacle(
        obstacle.name, drone_world[0] + obstacle.x, drone_world[1] + obstacle.y, obstacle.size
    )
