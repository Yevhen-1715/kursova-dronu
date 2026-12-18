from typing import List

from .costmap import Costmap
from .geometry import Point

MODES = {"off": 0, "single": 1, "converge": None}


def _shorten_once(points: List[Point], costmap: Costmap) -> List[Point]:
    result = [points[0]]
    for b, c in zip(points[1:], points[2:]):
        a = result[-1]
        if not costmap.segment_is_free(a, c):
            result.append(b)
            continue
        detour = costmap.segment_cost(a, b) + costmap.segment_cost(b, c)
        if costmap.segment_cost(a, c) > detour * 1.001:
            result.append(b)
    result.append(points[-1])
    return result


def smooth_path(
    points: List[Point], costmap: Costmap, mode: str = "converge"
) -> List[Point]:
    if mode not in MODES:
        raise ValueError(f"Невідомий режим згладжування '{mode}'")
    passes = MODES[mode]
    current = list(points)
    while len(current) > 2 and passes != 0:
        shorter = _shorten_once(current, costmap)
        if len(shorter) == len(current):
            break
        current = shorter
        if passes is not None:
            passes -= 1
    return current
