import heapq
import math
from typing import Callable

from ..costmap import Costmap
from ..grid_map import Cell
from .base import GridPlanner, SearchResult

STRAIGHT = ((0, 1), (1, 0), (0, -1), (-1, 0))
DIAGONAL = ((1, 1), (1, -1), (-1, 1), (-1, -1))


class AStarPlanner(GridPlanner):
    def __init__(
        self,
        heuristic: Callable[[Cell, Cell], float],
        neighbours: int = 8,
        weight: float = 1.0,
    ):
        if neighbours not in (4, 8):
            raise ValueError("Підтримується модель сусідства 4 або 8")
        if weight < 0.0:
            raise ValueError("Вага евристики не може бути від'ємною")
        self._heuristic = heuristic
        self._weight = weight
        self._moves = [(dr, dc, 1.0) for dr, dc in STRAIGHT]
        if neighbours == 8:
            self._moves += [(dr, dc, math.sqrt(2.0)) for dr, dc in DIAGONAL]

    def search(
        self, costmap: Costmap, start: Cell, goal: Cell
    ) -> SearchResult:
        if not costmap.is_free(start) or not costmap.is_free(goal):
            return SearchResult()

        g_score = {start: 0.0}
        parent = {start: None}
        closed = set()
        h_start = self._weight * self._heuristic(start, goal)
        queue = [(h_start, h_start, start)]

        while queue:
            _, _, current = heapq.heappop(queue)
            if current in closed:
                continue
            closed.add(current)
            if current == goal:
                cells = self._restore(parent, goal)
                return SearchResult(cells, len(closed), g_score[goal])

            for cell, step in self._neighbours(costmap, current):
                if cell in closed:
                    continue
                g = g_score[current] + step
                if g < g_score.get(cell, math.inf) - 1e-9:
                    g_score[cell] = g
                    parent[cell] = current
                    h = self._weight * self._heuristic(cell, goal)
                    heapq.heappush(queue, (g + h, h, cell))

        return SearchResult(expanded=len(closed))

    def _neighbours(self, costmap: Costmap, cell: Cell):
        row, col = cell
        for dr, dc, length in self._moves:
            target = (row + dr, col + dc)
            if not costmap.is_free(target):
                continue
            if dr and dc and not (
                costmap.is_free((row + dr, col))
                and costmap.is_free((row, col + dc))
            ):
                continue
            mean_cost = 0.5 * float(costmap.cost[cell] + costmap.cost[target])
            yield target, length * mean_cost

    @staticmethod
    def _restore(parent, goal: Cell):
        cells = []
        cell = goal
        while cell is not None:
            cells.append(cell)
            cell = parent[cell]
        return cells[::-1]
