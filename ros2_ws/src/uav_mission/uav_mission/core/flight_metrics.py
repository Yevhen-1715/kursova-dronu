import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from .geometry import Point, distance


@dataclass
class FlightMetrics:
    min_step: float = 0.02
    travelled: float = 0.0
    min_obstacle_distance: float = math.inf
    started_at: Optional[float] = None
    finished_at: Optional[float] = None
    plans: List[Dict] = field(default_factory=list)
    _last: Optional[Point] = None

    def start(self, now: float) -> None:
        if self.started_at is None:
            self.started_at = now

    def finish(self, now: float) -> None:
        if self.finished_at is None:
            self.finished_at = now

    @property
    def active(self) -> bool:
        return self.started_at is not None and self.finished_at is None

    def add_position(self, point: Point) -> None:
        if not self.active:
            return
        if self._last is None:
            self._last = point
            return
        step = distance(self._last, point)
        if step >= self.min_step:
            self.travelled += step
            self._last = point

    def add_obstacle_distance(self, value: float) -> None:
        if self.active:
            self.min_obstacle_distance = min(self.min_obstacle_distance, value)

    def add_plan(self, plan: Dict) -> None:
        self.plans.append(plan)

    def summary(self) -> Dict:
        first = [plan for plan in self.plans if plan["reason"] == "new_goal"]
        duration = None
        if self.started_at is not None and self.finished_at is not None:
            duration = self.finished_at - self.started_at
        nearest = self.min_obstacle_distance
        times = [plan["time_ms"] for plan in self.plans]
        return {
            "planned_length": sum(plan["length"] for plan in first),
            "travelled": self.travelled,
            "duration": duration,
            "min_obstacle_distance": None if math.isinf(nearest) else nearest,
            "planning_time_mean_ms": sum(times) / len(times) if times else None,
            "planning_time_max_ms": max(times, default=None),
            "expanded": sum(plan["expanded"] for plan in self.plans),
            "replans": len(self.plans) - len(first),
            "straight_moves": sum(plan["straight_moves"] for plan in first),
            "diagonal_moves": sum(plan["diagonal_moves"] for plan in first),
            "turns": sum(plan["turns"] for plan in first),
        }
