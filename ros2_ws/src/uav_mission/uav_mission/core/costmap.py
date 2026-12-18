from dataclasses import dataclass
from typing import Sequence

import numpy as np

from .geometry import Point, distance, sample_polyline
from .grid_map import Cell, GridMap, clearance_field


@dataclass(frozen=True)
class Costmap:
    grid: GridMap
    blocked: np.ndarray
    cost: np.ndarray

    def is_free(self, cell: Cell) -> bool:
        return self.grid.contains(cell) and not self.blocked[cell]

    def segment_is_free(self, a: Point, b: Point) -> bool:
        samples = sample_polyline([a, b], self.grid.resolution / 4.0)
        return all(self.is_free(self.grid.world_to_cell(p)) for p in samples)

    def path_is_free(self, points: Sequence[Point]) -> bool:
        return all(self.segment_is_free(a, b) for a, b in zip(points, points[1:]))

    def segment_cost(self, a: Point, b: Point) -> float:
        samples = sample_polyline([a, b], self.grid.resolution / 4.0)
        mean = np.mean([self.cost[self.grid.world_to_cell(p)] for p in samples])
        return distance(a, b) * float(mean)


def build_costmap(
    grid: GridMap,
    start: Point,
    clearance: float,
    occupied_threshold: int = 65,
    unknown_cost: float = 2.0,
    unknown_gap: float = 0.15,
) -> Costmap:
    if unknown_cost < 1.0:
        raise ValueError("Вартість невідомої клітини має бути не меншою за 1")
    field = clearance_field(
        grid.occupied_mask(occupied_threshold), grid.resolution, clearance
    )
    blocked = field < clearance

    start_cell = grid.world_to_cell(start)
    if grid.contains(start_cell) and blocked[start_cell]:
        rows, cols = np.ogrid[: grid.shape[0], : grid.shape[1]]
        gap = np.hypot(rows - start_cell[0], cols - start_cell[1])
        escape = (
            (gap * grid.resolution <= clearance)
            & (field >= field[start_cell])
            & (field > 0.0)
        )
        blocked &= ~escape

    unknown = grid.unknown_mask()
    if unknown_gap > 0.0:
        unknown &= np.isinf(
            clearance_field(~unknown, grid.resolution, unknown_gap)
        )
    cost = np.where(unknown, unknown_cost, 1.0)
    return Costmap(grid, blocked, cost)
