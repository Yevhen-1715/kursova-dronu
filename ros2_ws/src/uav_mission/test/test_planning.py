import math

import numpy as np
import pytest

from uav_mission.core.costmap import Costmap, build_costmap
from uav_mission.core.geometry import count_turns, polyline_length
from uav_mission.core.grid_map import GridMap
from uav_mission.core.path_planner import PathPlanner, PlannerSettings
from uav_mission.core.planning import create_planner
from uav_mission.core.planning.astar import AStarPlanner
from uav_mission.core.planning.heuristics import octile, zero
from uav_mission.core.smoothing import smooth_path


def raw_costmap(rows):
    blocked = np.array([[char == "#" for char in row] for row in rows])
    grid = GridMap(np.where(blocked, 100, 0), 1.0, (0.0, 0.0))
    return Costmap(grid, blocked, np.ones(blocked.shape))


def test_octile_heuristic():
    assert octile((0, 0), (3, 3)) == pytest.approx(3 * math.sqrt(2))
    assert octile((0, 0), (2, 5)) == pytest.approx(3 + 2 * math.sqrt(2))
    assert octile((4, 4), (4, 4)) == 0


def test_variant_24_uses_diagonal_moves_on_empty_map():
    result = create_planner("B").search(raw_costmap(["." * 10] * 10), (0, 0), (4, 9))
    assert result.cost == pytest.approx(5 + 4 * math.sqrt(2))
    assert (result.diagonal_moves, result.straight_moves) == (4, 5)
    assert result.cells[0] == (0, 0) and result.cells[-1] == (4, 9)


def test_four_connected_planner_has_no_diagonal_moves():
    result = create_planner("A").search(raw_costmap(["." * 6] * 6), (0, 0), (3, 5))
    assert result.cost == 8 and result.diagonal_moves == 0


def test_corner_cutting_is_forbidden():
    result = create_planner("B").search(raw_costmap([".#", ".."]), (0, 0), (1, 1))
    assert result.cells == [(0, 0), (1, 0), (1, 1)]
    closed = create_planner("B").search(raw_costmap([".#", "#."]), (0, 0), (1, 1))
    assert not closed.found


def test_unreachable_goal_gives_empty_result():
    result = create_planner("B").search(
        raw_costmap(["..#..", "..#..", "..#.."]), (0, 0), (0, 4)
    )
    assert not result.found and result.expanded == 6
    assert math.isinf(result.cost)


@pytest.mark.parametrize("start, goal", [((0, 2), (0, 0)), ((0, 0), (9, 9))])
def test_blocked_or_outside_endpoints(start, goal):
    costmap = raw_costmap(["..#", "..."])
    assert not create_planner("B").search(costmap, start, goal).found


def test_start_equals_goal():
    result = create_planner("B").search(raw_costmap(["..", ".."]), (1, 1), (1, 1))
    assert result.cells == [(1, 1)] and result.cost == 0


def test_astar_is_optimal_on_random_maps():
    rng = np.random.default_rng(24)
    astar, dijkstra = create_planner("B"), create_planner("D")
    solved = 0
    for _ in range(40):
        blocked = rng.random((25, 25)) < 0.25
        blocked[0, 0] = blocked[24, 24] = False
        cost = np.where(rng.random((25, 25)) < 0.3, 2.0, 1.0)
        costmap = Costmap(GridMap(blocked * 100, 1.0, (0, 0)), blocked, cost)
        a = astar.search(costmap, (0, 0), (24, 24))
        d = dijkstra.search(costmap, (0, 0), (24, 24))
        assert a.found == d.found
        if a.found:
            solved += 1
            assert a.cost == pytest.approx(d.cost)
            assert a.expanded <= d.expanded
    assert solved > 10


def test_weighted_astar_cost_is_bounded():
    costmap = raw_costmap(["." * 30] * 10 + ["#" * 25 + "." * 5] + ["." * 30] * 10)
    best = create_planner("B").search(costmap, (2, 2), (18, 2))
    fast = create_planner("C").search(costmap, (2, 2), (18, 2))
    assert best.cost <= fast.cost <= 1.5 * best.cost


def test_planner_configuration_errors():
    with pytest.raises(ValueError):
        create_planner("Z")
    with pytest.raises(ValueError):
        AStarPlanner(octile, neighbours=6)
    with pytest.raises(ValueError):
        AStarPlanner(zero, weight=-1.0)


def make_planner(**changes):
    settings = PlannerSettings(**{"clearance": 0.7, **changes})
    return PathPlanner(create_planner("B"), settings)


def test_plan_keeps_clearance_from_wall(wall_grid):
    plan = make_planner().plan(wall_grid, [], (2.0, 2.0), (8.0, 2.0))
    wall = [(5.05, 0.05 + 0.1 * i) for i in range(70)]
    from uav_mission.core.geometry import sample_polyline

    gap = min(
        math.dist(p, w) for p in sample_polyline(plan.points, 0.05) for w in wall
    )
    assert gap >= 0.7 - wall_grid.resolution
    assert plan.points[0] == (2.0, 2.0) and plan.points[-1] == (8.0, 2.0)
    assert plan.turns >= 1 and plan.length > 6.0


def test_new_obstacle_changes_plan(empty_grid):
    planner = make_planner()
    direct = planner.plan(empty_grid, [], (1.0, 5.0), (9.0, 5.0))
    detour = planner.plan(empty_grid, [(5.0, 5.0)], (1.0, 5.0), (9.0, 5.0))
    assert len(direct.points) == 2
    assert detour.length > direct.length


def test_goal_in_wall_has_no_plan(wall_grid):
    assert make_planner().plan(wall_grid, [], (2.0, 2.0), (5.05, 2.0)) is None


def test_goal_outside_map_is_planned_through_unknown_cells(empty_grid):
    plan = make_planner().plan(empty_grid, [], (5.0, 5.0), (12.0, 5.0))
    assert plan is not None and plan.points[-1] == (12.0, 5.0)


def test_smoothing_modes(wall_grid):
    costmap = build_costmap(wall_grid, (2.0, 2.0), 0.7)
    cells = create_planner("B").search(costmap, (20, 20), (20, 80)).cells
    points = [wall_grid.cell_to_world(cell) for cell in cells]
    raw = smooth_path(points, costmap, "off")
    single = smooth_path(points, costmap, "single")
    full = smooth_path(points, costmap, "converge")
    assert raw == points
    assert len(full) <= len(single) < len(raw)
    assert polyline_length(full) <= polyline_length(raw)
    assert count_turns(full) <= count_turns(raw)
    assert costmap.path_is_free(full)
    with pytest.raises(ValueError):
        smooth_path(points, costmap, "unknown")


def test_smoothing_does_not_shortcut_through_unknown_cells(empty_grid):
    empty_grid.data[0:30, 30:60] = -1
    costmap = build_costmap(empty_grid, (1.0, 1.0), 0.3, unknown_cost=10.0)
    points = [(1.0, 1.0), (4.5, 4.5), (8.0, 1.0)]
    assert smooth_path(points, costmap) == points
