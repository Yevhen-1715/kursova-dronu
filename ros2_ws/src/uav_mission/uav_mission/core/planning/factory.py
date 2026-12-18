from typing import Callable, Dict

from .astar import AStarPlanner
from .base import GridPlanner
from .heuristics import manhattan, octile, zero

PLANNERS: Dict[str, Callable[[], GridPlanner]] = {
    "A": lambda: AStarPlanner(manhattan, neighbours=4),
    "B": lambda: AStarPlanner(octile, neighbours=8),
    "C": lambda: AStarPlanner(octile, neighbours=8, weight=1.5),
    "D": lambda: AStarPlanner(zero, neighbours=8, weight=0.0),
}


def create_planner(name: str) -> GridPlanner:
    if name not in PLANNERS:
        known = ", ".join(sorted(PLANNERS))
        raise ValueError(f"Невідомий алгоритм '{name}', доступні: {known}")
    return PLANNERS[name]()
