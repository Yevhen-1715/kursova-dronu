import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

Stamps = Dict[str, Optional[float]]


@dataclass(frozen=True)
class SafetyLimits:
    data_timeouts: Dict[str, float]
    critical_distance: float


def stale_source(
    stamps: Stamps, now: float, timeouts: Dict[str, float]
) -> Optional[str]:
    for name, timeout in timeouts.items():
        stamp = stamps.get(name)
        if stamp is None or now - stamp > timeout:
            return name
    return None


def find_fault(
    stamps: Stamps, now: float, nearest: float, limits: SafetyLimits
) -> Optional[str]:
    source = stale_source(stamps, now, limits.data_timeouts)
    if source is not None:
        return f"немає актуальних даних: {source}"
    if nearest < limits.critical_distance:
        return f"критична відстань до перешкоди: {nearest:.2f} м"
    return None


def nearest_obstacle(points: np.ndarray) -> float:
    if len(points) == 0:
        return math.inf
    return float(np.hypot(points[:, 0], points[:, 1]).min())


def nearest_in_direction(
    points: np.ndarray, direction: Tuple[float, float], half_angle: float
) -> float:
    norm = math.hypot(*direction)
    if len(points) == 0 or norm == 0.0:
        return math.inf
    gaps = np.hypot(points[:, 0], points[:, 1])
    ahead = points[:, 0] * direction[0] + points[:, 1] * direction[1]
    inside = ahead >= gaps * norm * math.cos(half_angle)
    return float(gaps[inside].min()) if inside.any() else math.inf


class Debounce:
    def __init__(self, count: int):
        self._required = max(1, count)
        self._hits = 0

    def update(self, active: bool) -> bool:
        self._hits = self._hits + 1 if active else 0
        return self._hits >= self._required
