import math
from typing import Callable, Dict

Heuristic = Callable[[int, int], float]

NO_HEURISTIC = "none"


def manhattan(d_row: int, d_col: int) -> float:
    return float(d_row + d_col)


def diagonal(d_row: int, d_col: int) -> float:
    longer = max(d_row, d_col)
    shorter = min(d_row, d_col)
    return longer + (math.sqrt(2.0) - 1.0) * shorter


def euclidean(d_row: int, d_col: int) -> float:
    return math.hypot(d_row, d_col)


def zero(d_row: int, d_col: int) -> float:
    return 0.0


_HEURISTICS: Dict[str, Heuristic] = {
    "manhattan": manhattan,
    "diagonal": diagonal,
    "euclidean": euclidean,
    NO_HEURISTIC: zero,
}


def heuristic_by_name(name: str) -> Heuristic:
    try:
        return _HEURISTICS[name]
    except KeyError:
        raise ValueError(f"unknown heuristic: {name}") from None
