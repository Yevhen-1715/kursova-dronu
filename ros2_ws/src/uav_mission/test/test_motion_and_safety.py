import math

import numpy as np
import pytest

from uav_mission.core.obstacle_layer import ObstacleLayer, scan_to_points
from uav_mission.core.path_monitor import find_blockage
from uav_mission.core.path_tracker import (
    PathProgress,
    PathTracker,
    SpeedLimits,
    limit_change,
    speed_for_distance,
)
from uav_mission.core.safety_rules import (
    Debounce,
    SafetyLimits,
    find_fault,
    nearest_in_direction,
    nearest_obstacle,
)

LIMITS = SpeedLimits(maximum=0.8)


@pytest.mark.parametrize(
    "remaining, expected", [(10.0, 0.8), (1.0, 0.5), (0.05, 0.1)]
)
def test_speed_decreases_near_goal(remaining, expected):
    assert speed_for_distance(remaining, LIMITS) == pytest.approx(expected)


def test_invalid_speed_limits():
    with pytest.raises(ValueError):
        SpeedLimits(maximum=0.05)


def test_acceleration_limit():
    assert limit_change((0, 0), (1.0, 0), 0.1) == pytest.approx((0.1, 0))
    assert limit_change((0.95, 0), (1.0, 0), 0.1) == (1.0, 0)


def test_tracker_never_exceeds_speed_limit_and_reaches_goal():
    path = [(0, 0), (3, 0), (3, 3), (0, 3)]
    tracker, progress = PathTracker(path, LIMITS, 0.4), PathProgress(path)
    position, deviation = (0.0, 0.0), 0.0
    for _ in range(600):
        vx, vy = tracker.velocity(position)
        assert math.hypot(vx, vy) <= 0.8 + 1e-9
        position = (position[0] + vx * 0.1, position[1] + vy * 0.1)
        nearest = progress.remaining(position)[0]
        deviation = max(deviation, math.dist(position, nearest))
        if math.dist(position, path[-1]) < 0.1:
            break
    assert math.dist(position, path[-1]) < 0.1
    assert deviation < 0.3


def test_tracker_returns_to_path_after_drift():
    tracker = PathTracker([(0, 0), (5, 0)], LIMITS, lookahead=0.4)
    vx, vy = tracker.velocity((1.0, 0.3))
    assert vx > 0 and vy < 0


def test_tracker_slows_before_corner():
    tracker = PathTracker([(0, 0), (5, 0), (5, 5)], LIMITS, lookahead=0.4)
    assert math.hypot(*tracker.velocity((1.0, 0))) == pytest.approx(0.8)
    assert math.hypot(*tracker.velocity((4.8, 0))) < 0.5


def test_tracker_at_goal_and_bad_arguments():
    assert PathTracker([(0, 0), (1, 0)], LIMITS, 0.4).velocity((1, 0)) == (0, 0)
    with pytest.raises(ValueError):
        PathTracker([(0, 0)], LIMITS, 0.4)
    with pytest.raises(ValueError):
        PathTracker([(0, 0), (1, 0)], LIMITS, 0.0)


def test_blockage_is_found_only_ahead():
    path = [(0, 0), (5, 0)]
    point = find_blockage(path, [(3.0, 0.2)], 0.5)
    assert point is not None and 2.4 < point[0] < 3.0
    assert find_blockage(path, [(3.0, 1.0)], 0.5) is None
    assert find_blockage(path, [(-0.2, 0.0)], 0.5, ignore_radius=0.5) is None
    assert find_blockage(path, [], 0.5) is None
    assert find_blockage([], [(0, 0)], 0.5) is None


def test_scan_conversion_drops_invalid_ranges():
    points = scan_to_points([1.0, math.inf, math.nan, 0.01, 2.0], 0.0, math.pi / 2, 0.1, 10)
    assert points.shape == (2, 3)
    assert points[0] == pytest.approx((1, 0, 0))
    assert points[1] == pytest.approx((2, 0, 0))


def test_obstacle_layer_forgets_old_points():
    layer = ObstacleLayer(resolution=0.1, lifetime=5.0)
    layer.update([(1.02, 1.02), (1.04, 1.04)], now=0.0)
    assert layer.points() == [pytest.approx((1.05, 1.05))]
    layer.update([(2.0, 2.0)], now=4.0)
    assert len(layer.points()) == 2
    layer.update([], now=6.0)
    assert len(layer.points()) == 1
    with pytest.raises(ValueError):
        ObstacleLayer(0.0, 1.0)


def test_nearest_distances():
    points = np.array([[2.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    assert nearest_obstacle(points) == pytest.approx(1.0)
    assert nearest_in_direction(points, (1, 0), 0.5) == pytest.approx(2.0)
    assert math.isinf(nearest_in_direction(points, (-1, 0), 0.5))
    assert math.isinf(nearest_in_direction(points, (0, 0), 0.5))
    assert math.isinf(nearest_obstacle(np.empty((0, 3))))


def test_faults():
    limits = SafetyLimits({"LiDAR": 1.0, "TF": 1.0}, critical_distance=0.35)
    fresh = {"LiDAR": 9.5, "TF": 9.5}
    assert find_fault(fresh, 10.0, 2.0, limits) is None
    assert "TF" in find_fault({**fresh, "TF": 8.0}, 10.0, 2.0, limits)
    assert "LiDAR" in find_fault({"TF": 9.5}, 10.0, 2.0, limits)
    assert "0.30" in find_fault(fresh, 10.0, 0.3, limits)


def test_debounce_needs_consecutive_hits():
    check = Debounce(2)
    assert [check.update(x) for x in (True, False, True, True)] == [
        False, False, False, True,
    ]
