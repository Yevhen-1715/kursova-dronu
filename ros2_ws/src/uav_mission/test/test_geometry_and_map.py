import math

import numpy as np
import pytest

from uav_mission.core import geometry
from uav_mission.core.costmap import build_costmap
from uav_mission.core.grid_map import GridMap, clearance_field


def test_distance_is_waypoint_error():
    assert geometry.distance((3.0, 4.0), (0.0, 0.0)) == pytest.approx(5.0)


def test_polyline_length():
    assert geometry.polyline_length([(0, 0), (3, 0), (3, 4)]) == pytest.approx(7)
    assert geometry.polyline_length([(1, 1)]) == 0


def test_turns_are_counted_only_on_direction_change():
    assert geometry.count_turns([(0, 0), (1, 0), (2, 0), (2, 1)]) == 1


def test_projection_is_clamped_to_segment():
    project = geometry.project_on_segment
    assert project((1, 5), (0, 0), (2, 0)) == (1, 0)
    assert project((9, 0), (0, 0), (2, 0)) == (2, 0)
    assert project((9, 0), (1, 1), (1, 1)) == (1, 1)


def test_sampling_keeps_vertices_and_step():
    samples = geometry.sample_polyline([(0, 0), (1, 0), (1, 1)], 0.3)
    assert samples[0] == (0, 0) and samples[-1] == (1, 1) and (1, 0) in samples
    gaps = [geometry.distance(a, b) for a, b in zip(samples, samples[1:])]
    assert max(gaps) <= 0.3
    assert geometry.sample_polyline([], 0.1) == []
    with pytest.raises(ValueError):
        geometry.sample_polyline([(0, 0)], 0.0)


def test_world_to_cell_uses_floor_for_negative_coordinates():
    grid = GridMap(np.zeros((10, 10)), 0.5, (-2.0, -1.0))
    assert grid.world_to_cell((-2.0, -1.0)) == (0, 0)
    assert grid.world_to_cell((-2.01, -1.0)) == (0, -1)
    assert not grid.contains((0, -1))


def test_cell_round_trip(empty_grid):
    for cell in [(0, 0), (17, 63), (99, 99)]:
        assert empty_grid.world_to_cell(empty_grid.cell_to_world(cell)) == cell


def test_invalid_map_is_rejected():
    with pytest.raises(ValueError):
        GridMap(np.zeros((2, 2)), 0.0, (0, 0))
    with pytest.raises(ValueError):
        GridMap(np.zeros(4), 0.1, (0, 0))


def test_map_expansion_adds_unknown_cells_and_keeps_coordinates(wall_grid):
    grid = wall_grid.expanded_to([(-2.0, 5.0), (12.0, 5.0)], 1.0)
    assert grid.contains(grid.world_to_cell((-3.0, 5.0)))
    assert grid.contains(grid.world_to_cell((13.0, 5.0)))
    assert grid.data[grid.world_to_cell((5.05, 2.0))] == 100
    assert grid.data[grid.world_to_cell((-1.0, 5.0))] == -1
    assert wall_grid.expanded_to([(5.0, 5.0)], 1.0) is wall_grid
    assert wall_grid.expanded_to([], 1.0) is wall_grid


def test_added_obstacles_do_not_change_source_map(empty_grid):
    grid = empty_grid.with_obstacles([(1.0, 1.0), (50.0, 50.0)])
    assert grid.data.sum() == 100
    assert empty_grid.data.sum() == 0


def test_clearance_field_values():
    occupied = np.zeros((21, 21), dtype=bool)
    occupied[10, 10] = True
    field = clearance_field(occupied, 0.1, 0.5)
    assert field[10, 10] == 0
    assert field[10, 13] == pytest.approx(0.3)
    assert field[13, 14] == pytest.approx(0.5)
    assert math.isinf(field[10, 16])


def test_clearance_field_when_radius_exceeds_map():
    field = clearance_field(np.array([[True, False]]), 0.1, 2.0)
    assert field[0, 1] == pytest.approx(0.1)


def test_costmap_blocks_cells_within_clearance(wall_grid):
    costmap = build_costmap(wall_grid, (1.0, 1.0), 0.7)
    row = 20
    assert not costmap.is_free((row, 50 - 6))
    assert costmap.is_free((row, 50 - 7))
    assert not costmap.is_free((row, 200))


def test_costmap_lets_drone_leave_forbidden_zone(wall_grid):
    start = (4.65, 2.05)
    costmap = build_costmap(wall_grid, start, 0.7)
    row, col = wall_grid.world_to_cell(start)
    assert costmap.is_free((row, col))
    assert costmap.is_free((row, col - 1))
    assert not costmap.is_free((row, col + 1))


def test_unknown_cells_cost_more(empty_grid):
    empty_grid.data[:, 50:] = -1
    costmap = build_costmap(empty_grid, (1.0, 1.0), 0.5, unknown_cost=3.0)
    assert costmap.cost[10, 10] == 1.0 and costmap.cost[10, 60] == 3.0
    assert costmap.segment_cost((1, 1), (2, 1)) == pytest.approx(1.0)
    assert costmap.segment_cost((6, 1), (7, 1)) == pytest.approx(3.0)
    with pytest.raises(ValueError):
        build_costmap(empty_grid, (1.0, 1.0), 0.5, unknown_cost=0.5)


def test_gaps_between_lidar_rays_are_not_unknown_territory(empty_grid):
    empty_grid.data[10, 10] = -1
    empty_grid.data[50:, :] = -1
    costmap = build_costmap(empty_grid, (1.0, 1.0), 0.5)
    assert costmap.cost[10, 10] == 1.0
    assert costmap.cost[60, 10] == 2.0
    strict = build_costmap(empty_grid, (1.0, 1.0), 0.5, unknown_gap=0.0)
    assert strict.cost[10, 10] == 2.0
