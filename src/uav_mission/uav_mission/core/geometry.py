import math
from typing import Sequence, Tuple

Point = Tuple[float, float]


def distance(a: Point, b: Point) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def polyline_length(points: Sequence[Point]) -> float:
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def heading(a: Point, b: Point) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def closest_point_on_segment(point: Point, a: Point, b: Point) -> Tuple[Point, float]:
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    squared_length = dx * dx + dy * dy
    if squared_length == 0.0:
        return a, 0.0
    ratio = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / squared_length
    ratio = max(0.0, min(1.0, ratio))
    return (a[0] + ratio * dx, a[1] + ratio * dy), ratio
