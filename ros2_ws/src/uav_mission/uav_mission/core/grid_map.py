import math
from dataclasses import dataclass
from typing import Iterable, Tuple

import numpy as np

from .geometry import Point

Cell = Tuple[int, int]

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


@dataclass(frozen=True)
class GridMap:
    data: np.ndarray
    resolution: float
    origin: Point

    def __post_init__(self):
        if self.resolution <= 0.0:
            raise ValueError("Розмір клітини має бути додатним")
        if self.data.ndim != 2:
            raise ValueError("Карта має бути двовимірною")

    @property
    def shape(self) -> Tuple[int, int]:
        return self.data.shape

    def world_to_cell(self, point: Point) -> Cell:
        col = math.floor((point[0] - self.origin[0]) / self.resolution)
        row = math.floor((point[1] - self.origin[1]) / self.resolution)
        return row, col

    def cell_to_world(self, cell: Cell) -> Point:
        row, col = cell
        return (
            self.origin[0] + (col + 0.5) * self.resolution,
            self.origin[1] + (row + 0.5) * self.resolution,
        )

    def contains(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.shape[0] and 0 <= cell[1] < self.shape[1]

    def occupied_mask(self, threshold: int) -> np.ndarray:
        return self.data >= threshold

    def unknown_mask(self) -> np.ndarray:
        return self.data < 0

    def expanded_to(self, points: Iterable[Point], margin: float) -> "GridMap":
        cells = [self.world_to_cell(p) for p in points]
        if not cells:
            return self
        pad = math.ceil(margin / self.resolution)
        rows, cols = zip(*cells)
        top = max(0, pad - min(rows))
        left = max(0, pad - min(cols))
        bottom = max(0, max(rows) + pad + 1 - self.shape[0])
        right = max(0, max(cols) + pad + 1 - self.shape[1])
        if not (top or left or bottom or right):
            return self
        data = np.pad(
            self.data, ((top, bottom), (left, right)), constant_values=UNKNOWN
        )
        origin = (
            self.origin[0] - left * self.resolution,
            self.origin[1] - top * self.resolution,
        )
        return GridMap(data, self.resolution, origin)

    def with_obstacles(self, points: Iterable[Point]) -> "GridMap":
        data = self.data.copy()
        for point in points:
            cell = self.world_to_cell(point)
            if self.contains(cell):
                data[cell] = OCCUPIED
        return GridMap(data, self.resolution, self.origin)


def clearance_field(
    occupied: np.ndarray, resolution: float, radius: float
) -> np.ndarray:
    field = np.full(occupied.shape, np.inf)
    height, width = occupied.shape
    reach = math.ceil(radius / resolution)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            offset = math.hypot(dr, dc) * resolution
            if offset > radius or abs(dr) >= height or abs(dc) >= width:
                continue
            target = field[
                max(0, dr):height + min(0, dr), max(0, dc):width + min(0, dc)
            ]
            source = occupied[
                max(0, -dr):height + min(0, -dr), max(0, -dc):width + min(0, -dc)
            ]
            target[source & (target > offset)] = offset
    return field
