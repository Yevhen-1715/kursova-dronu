import math
from typing import Dict, Iterable, List, Sequence, Tuple

import numpy as np

from .geometry import Point


def scan_to_points(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
) -> np.ndarray:
    values = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(values.size)
    valid = np.isfinite(values) & (values > range_min) & (values < range_max)
    values, angles = values[valid], angles[valid]
    return np.column_stack(
        (values * np.cos(angles), values * np.sin(angles), np.zeros(values.size))
    )


class ObstacleLayer:
    def __init__(self, resolution: float, lifetime: float):
        if resolution <= 0.0 or lifetime <= 0.0:
            raise ValueError("Параметри шару мають бути додатними")
        self._resolution = resolution
        self._lifetime = lifetime
        self._seen: Dict[Tuple[int, int], float] = {}

    def update(self, points: Iterable[Point], now: float) -> None:
        for x, y in points:
            key = (
                math.floor(x / self._resolution),
                math.floor(y / self._resolution),
            )
            self._seen[key] = now
        self._seen = {
            key: stamp
            for key, stamp in self._seen.items()
            if now - stamp <= self._lifetime
        }

    def points(self) -> List[Point]:
        return [
            ((ix + 0.5) * self._resolution, (iy + 0.5) * self._resolution)
            for ix, iy in self._seen
        ]
