import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from .geometry import Point, distance, project_on_segment, turn_angle

Velocity = Tuple[float, float]


@dataclass(frozen=True)
class SpeedLimits:
    maximum: float
    minimum: float = 0.1
    gain: float = 0.5
    corner: float = 0.3
    corner_angle: float = math.radians(20.0)
    acceleration: float = 0.8

    def __post_init__(self):
        if not 0.0 < self.minimum <= self.maximum:
            raise ValueError("Потрібно 0 < мінімальна <= гранична швидкість")


def speed_for_distance(remaining: float, limits: SpeedLimits) -> float:
    return max(limits.minimum, min(limits.maximum, limits.gain * remaining))


def limit_change(previous: Velocity, target: Velocity, step: float) -> Velocity:
    dx, dy = target[0] - previous[0], target[1] - previous[1]
    change = math.hypot(dx, dy)
    if change <= step:
        return target
    return previous[0] + dx * step / change, previous[1] + dy * step / change


class PathProgress:
    def __init__(self, points: Sequence[Point]):
        if len(points) < 2:
            raise ValueError("Шлях має містити щонайменше дві точки")
        self._points: List[Point] = list(points)
        self._segment = 0

    @property
    def goal(self) -> Point:
        return self._points[-1]

    def remaining(self, position: Point) -> List[Point]:
        nearest = self._advance(position)
        return [nearest, *self._points[self._segment + 1:]]

    def _advance(self, position: Point) -> Point:
        i = self._segment
        best = project_on_segment(position, self._points[i], self._points[i + 1])
        while i + 2 < len(self._points):
            following = project_on_segment(
                position, self._points[i + 1], self._points[i + 2]
            )
            if distance(position, following) > distance(position, best):
                break
            i += 1
            best = following
        self._segment = i
        return best


class PathTracker:
    def __init__(
        self, points: Sequence[Point], limits: SpeedLimits, lookahead: float
    ):
        if lookahead <= 0.0:
            raise ValueError("Випередження має бути додатним")
        self._progress = PathProgress(points)
        self._limits = limits
        self._lookahead = lookahead

    def velocity(self, position: Point) -> Velocity:
        path = self._progress.remaining(position)
        target = self._point_ahead(path)
        gap = distance(position, target)
        if gap < 1e-6:
            return 0.0, 0.0
        to_goal = distance(position, self._progress.goal)
        speed = min(
            speed_for_distance(to_goal, self._limits), self._corner_speed(path)
        )
        return (
            speed * (target[0] - position[0]) / gap,
            speed * (target[1] - position[1]) / gap,
        )

    def _point_ahead(self, path: Sequence[Point]) -> Point:
        left = self._lookahead
        for a, b in zip(path, path[1:]):
            length = distance(a, b)
            if length >= left:
                share = left / length
                return a[0] + (b[0] - a[0]) * share, a[1] + (b[1] - a[1]) * share
            left -= length
        return path[-1]

    def _corner_speed(self, path: Sequence[Point]) -> float:
        travelled = 0.0
        for a, b, c in zip(path, path[1:], path[2:]):
            step = distance(a, b)
            travelled += step
            if step > 0.0 and turn_angle(a, b, c) > self._limits.corner_angle:
                return self._limits.corner + self._limits.gain * travelled
        return self._limits.maximum
