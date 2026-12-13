import math
from dataclasses import dataclass
from typing import Tuple

ORTHOGONAL_COST = 1.0
DIAGONAL_COST = math.sqrt(2.0)


@dataclass(frozen=True)
class Move:
    d_row: int
    d_col: int
    cost: float

    @property
    def is_diagonal(self) -> bool:
        return self.d_row != 0 and self.d_col != 0


@dataclass(frozen=True)
class Neighborhood:
    connectivity: int
    moves: Tuple[Move, ...]


_ORTHOGONAL_MOVES = (
    Move(0, 1, ORTHOGONAL_COST),
    Move(1, 0, ORTHOGONAL_COST),
    Move(0, -1, ORTHOGONAL_COST),
    Move(-1, 0, ORTHOGONAL_COST),
)

_DIAGONAL_MOVES = (
    Move(1, 1, DIAGONAL_COST),
    Move(1, -1, DIAGONAL_COST),
    Move(-1, -1, DIAGONAL_COST),
    Move(-1, 1, DIAGONAL_COST),
)

FOUR_CONNECTED = Neighborhood(4, _ORTHOGONAL_MOVES)
EIGHT_CONNECTED = Neighborhood(8, _ORTHOGONAL_MOVES + _DIAGONAL_MOVES)

_NEIGHBORHOODS = {4: FOUR_CONNECTED, 8: EIGHT_CONNECTED}


def neighborhood_for(connectivity: int) -> Neighborhood:
    try:
        return _NEIGHBORHOODS[connectivity]
    except KeyError:
        raise ValueError(f"unsupported grid connectivity: {connectivity}") from None
