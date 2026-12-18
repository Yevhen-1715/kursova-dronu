from dataclasses import dataclass
from typing import Iterable, List, Optional

from .costmap import Costmap, build_costmap
from .geometry import Point, count_turns, polyline_length
from .grid_map import GridMap
from .planning import GridPlanner, SearchResult
from .smoothing import smooth_path


@dataclass(frozen=True)
class PlannerSettings:
    clearance: float
    smoothing: str = "converge"
    occupied_threshold: int = 65
    unknown_cost: float = 2.0
    unknown_gap: float = 0.15
    map_margin: float = 1.0


@dataclass(frozen=True)
class Plan:
    points: List[Point]
    search: SearchResult
    costmap: Costmap

    @property
    def length(self) -> float:
        return polyline_length(self.points)

    @property
    def turns(self) -> int:
        return count_turns(self.points)


class PathPlanner:
    def __init__(self, algorithm: GridPlanner, settings: PlannerSettings):
        self._algorithm = algorithm
        self._settings = settings

    def plan(
        self,
        grid: GridMap,
        obstacles: Iterable[Point],
        start: Point,
        goal: Point,
    ) -> Optional[Plan]:
        settings = self._settings
        grid = grid.expanded_to([start, goal], settings.map_margin)
        costmap = build_costmap(
            grid.with_obstacles(obstacles),
            start,
            settings.clearance,
            settings.occupied_threshold,
            settings.unknown_cost,
            settings.unknown_gap,
        )
        search = self._algorithm.search(
            costmap, grid.world_to_cell(start), grid.world_to_cell(goal)
        )
        if not search.found:
            return None
        inner = [grid.cell_to_world(cell) for cell in search.cells[1:-1]]
        points = smooth_path([start, *inner, goal], costmap, settings.smoothing)
        if not costmap.path_is_free(points):
            return None
        return Plan(points, search, costmap)
