import math
from bisect import bisect_right
from typing import List, Optional, Sequence

from .geometry import Point, closest_point_on_segment, distance


class PathTracker:
    def __init__(
        self, points: Sequence[Point], lookahead_distance: float, search_window: float = 1.0
    ):
        if len(points) < 2:
            raise ValueError("a path needs at least two points")
        if lookahead_distance <= 0.0:
            raise ValueError("lookahead distance must be positive")
        self._points: List[Point] = list(points)
        self._lookahead_distance = lookahead_distance
        self._search_window = max(search_window, lookahead_distance)
        self._arc_lengths = [0.0]
        for start, end in zip(self._points, self._points[1:]):
            self._arc_lengths.append(self._arc_lengths[-1] + distance(start, end))
        self._progress = 0.0
        self._cross_track_error = 0.0

    @property
    def points(self) -> List[Point]:
        return list(self._points)

    @property
    def total_length(self) -> float:
        return self._arc_lengths[-1]

    @property
    def progress(self) -> float:
        return self._progress

    @property
    def cross_track_error(self) -> float:
        return self._cross_track_error

    @property
    def remaining_length(self) -> float:
        return self.total_length - self._progress

    @property
    def current_segment(self) -> int:
        return self._segment_at(self._progress)

    def update(self, position: Point) -> None:
        window_end = self._progress + self._search_window
        best_arc = self._progress
        best_offset = distance(position, self.point_at(self._progress))
        for index in range(self.current_segment, len(self._points) - 1):
            if self._arc_lengths[index] > window_end:
                break
            closest, ratio = closest_point_on_segment(
                position, self._points[index], self._points[index + 1]
            )
            arc = self._arc_lengths[index] + ratio * (
                self._arc_lengths[index + 1] - self._arc_lengths[index]
            )
            offset = distance(position, closest)
            if arc >= self._progress and offset < best_offset:
                best_arc = arc
                best_offset = offset
        self._progress = best_arc
        self._cross_track_error = best_offset

    @property
    def lookahead_distance(self) -> float:
        return self._lookahead_distance

    def target_point(self, lookahead_distance: Optional[float] = None) -> Point:
        ahead = self._lookahead_distance if lookahead_distance is None else lookahead_distance
        return self.point_at(self._progress + ahead)

    def point_at(self, arc_length: float) -> Point:
        clamped = max(0.0, min(self.total_length, arc_length))
        index = self._segment_at(clamped)
        segment_length = self._arc_lengths[index + 1] - self._arc_lengths[index]
        if segment_length == 0.0:
            return self._points[index]
        ratio = (clamped - self._arc_lengths[index]) / segment_length
        start = self._points[index]
        end = self._points[index + 1]
        return start[0] + ratio * (end[0] - start[0]), start[1] + ratio * (end[1] - start[1])

    def distance_to_next_corner(self) -> float:
        following = self.current_segment + 1
        if following >= len(self._points) - 1:
            return math.inf
        return self._arc_lengths[following] - self._progress

    def points_after(self, arc_length: float) -> List[Point]:
        clamped = max(0.0, min(self.total_length, arc_length))
        following = [
            point
            for point, arc in zip(self._points, self._arc_lengths)
            if arc > clamped
        ]
        return [self.point_at(clamped)] + following

    def remaining_points(self) -> List[Point]:
        following = self.current_segment + 1
        return [self.point_at(self._progress)] + self._points[following:]

    def _segment_at(self, arc_length: float) -> int:
        index = bisect_right(self._arc_lengths, arc_length) - 1
        return max(0, min(len(self._points) - 2, index))
