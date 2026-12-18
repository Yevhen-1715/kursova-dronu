import math
from typing import List, Sequence, Tuple

Point = Tuple[float, float]


def distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def polyline_length(points: Sequence[Point]) -> float:
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def turn_angle(a: Point, b: Point, c: Point) -> float:
    first = math.atan2(b[1] - a[1], b[0] - a[0])
    second = math.atan2(c[1] - b[1], c[0] - b[0])
    delta = second - first
    return abs(math.atan2(math.sin(delta), math.cos(delta)))


def count_turns(points: Sequence[Point], threshold: float = 1e-3) -> int:
    return sum(
        turn_angle(a, b, c) > threshold
        for a, b, c in zip(points, points[1:], points[2:])
    )


def project_on_segment(p: Point, a: Point, b: Point) -> Point:
    dx, dy = b[0] - a[0], b[1] - a[1]
    squared = dx * dx + dy * dy
    if squared == 0.0:
        return a
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / squared
    t = max(0.0, min(1.0, t))
    return a[0] + t * dx, a[1] + t * dy


def sample_polyline(points: Sequence[Point], step: float) -> List[Point]:
    if step <= 0.0:
        raise ValueError("Крок дискретизації має бути додатним")
    if not points:
        return []
    samples = [points[0]]
    for a, b in zip(points, points[1:]):
        count = max(1, math.ceil(distance(a, b) / step))
        samples.extend(
            (a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)
            for i in range(1, count + 1)
        )
    return samples
