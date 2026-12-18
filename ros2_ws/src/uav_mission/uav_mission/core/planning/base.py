from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List

from ..costmap import Costmap
from ..grid_map import Cell


@dataclass(frozen=True)
class SearchResult:
    cells: List[Cell] = field(default_factory=list)
    expanded: int = 0
    cost: float = float("inf")

    @property
    def found(self) -> bool:
        return bool(self.cells)

    @property
    def diagonal_moves(self) -> int:
        return sum(
            a[0] != b[0] and a[1] != b[1]
            for a, b in zip(self.cells, self.cells[1:])
        )

    @property
    def straight_moves(self) -> int:
        return max(0, len(self.cells) - 1) - self.diagonal_moves


class GridPlanner(ABC):
    @abstractmethod
    def search(
        self, costmap: Costmap, start: Cell, goal: Cell
    ) -> SearchResult:
        pass
