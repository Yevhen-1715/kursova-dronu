#!/usr/bin/env python3
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "uav_mission"))

from uav_mission.core.costmap import build_costmap
from uav_mission.core.geometry import polyline_length
from uav_mission.core.grid_map import GridMap
from uav_mission.core.planning import PLANNERS, create_planner
from uav_mission.core.smoothing import smooth_path

REPEATS = 5


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "t3_static_1"
    folder = ROOT / "results" / name
    run = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    with np.load(folder / "map.npz") as archive:
        grid = GridMap(
            archive["data"], float(archive["resolution"]),
            tuple(archive["origin"].tolist()),
        )
    points = [tuple(p) for p in [run["start"], *run["targets"]]]
    print("алгоритм;розгорнуто;довжина до згладжування, м;після, м;пошук, мс")
    for code in sorted(PLANNERS):
        planner = create_planner(code)
        expanded, raw, smooth, elapsed = 0, 0.0, 0.0, 0.0
        for start, goal in zip(points, points[1:]):
            costmap = build_costmap(grid, start, run["clearance"])
            cells = grid.world_to_cell(start), grid.world_to_cell(goal)
            times = []
            for _ in range(REPEATS):
                begin = time.perf_counter()
                result = planner.search(costmap, *cells)
                times.append(time.perf_counter() - begin)
            path = [grid.cell_to_world(cell) for cell in result.cells]
            expanded += result.expanded
            raw += polyline_length(path)
            smooth += polyline_length(smooth_path(path, costmap))
            elapsed += min(times) * 1000.0
        print(f"{code};{expanded};{raw:.2f};{smooth:.2f};{elapsed:.1f}")


if __name__ == "__main__":
    main()
