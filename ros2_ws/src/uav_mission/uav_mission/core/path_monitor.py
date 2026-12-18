from typing import Iterable, Optional, Sequence

import numpy as np

from .geometry import Point, distance, sample_polyline


def find_blockage(
    path: Sequence[Point],
    obstacles: Iterable[Point],
    clearance: float,
    ignore_radius: float = 0.0,
    step: float = 0.05,
) -> Optional[Point]:
    cloud = np.asarray(list(obstacles), dtype=float)
    if cloud.size == 0 or len(path) < 2:
        return None
    for point in sample_polyline(path, step):
        if distance(point, path[0]) < ignore_radius:
            continue
        gaps = np.hypot(cloud[:, 0] - point[0], cloud[:, 1] - point[1])
        if gaps.min() < clearance:
            return point
    return None
