import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from uav_mission.core.grid_map import GridMap


@pytest.fixture
def empty_grid():
    return GridMap(np.zeros((100, 100), dtype=np.int8), 0.1, (0.0, 0.0))


@pytest.fixture
def wall_grid(empty_grid):
    data = empty_grid.data.copy()
    data[0:70, 50] = 100
    return GridMap(data, empty_grid.resolution, empty_grid.origin)
