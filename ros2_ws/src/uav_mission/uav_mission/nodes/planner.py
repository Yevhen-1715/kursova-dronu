import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String

from ..core.geometry import distance
from ..core.grid_map import GridMap
from ..core.mission import MissionState
from ..core.obstacle_layer import ObstacleLayer
from ..core.path_monitor import find_blockage
from ..core.path_planner import PathPlanner, PlannerSettings
from ..core.path_tracker import PathProgress
from ..core.planning import create_planner
from ..core.safety_rules import Debounce
from .common import (
    GOAL_TOPIC, LATCHED, PATH_TOPIC, PLAN_STATS_TOPIC, STATUS_TOPIC,
    MissionNode, Surroundings, from_json, run_node, to_json,
)


class PlannerNode(MissionNode):
    def __init__(self):
        super().__init__("planner")
        clearance = self.param("clearance", 0.7)
        self._threshold = self.param("occupied_threshold", 65)
        self._planner = PathPlanner(
            create_planner(self.param("algorithm", "B")),
            PlannerSettings(
                clearance=clearance,
                smoothing=self.param("smoothing", "converge"),
                occupied_threshold=self._threshold,
                unknown_cost=self.param("unknown_cost", 2.0),
                unknown_gap=self.param("unknown_gap", 0.15),
            ),
        )
        self._monitor_clearance = clearance - self.param("monitor_margin", 0.2)
        self._replan_pause = self.param("replan_pause", 1.5)
        self._timeout = self.param("planning_timeout", 15.0)
        self._layer = ObstacleLayer(
            self.param("layer_resolution", 0.05),
            self.param("layer_lifetime", 3.0),
        )
        self._blocked = Debounce(self.param("blocked_scans", 2))
        self._surroundings = Surroundings(self)

        self._grid = None
        self._goal = None
        self._path = None
        self._progress = None
        self._reason = None
        self._requested_at = 0.0
        self._request_clock = 0.0
        self._active = False

        self._path_publisher = self.create_publisher(Path, PATH_TOPIC, LATCHED)
        self._stats_publisher = self.create_publisher(
            String, PLAN_STATS_TOPIC, 10
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, LATCHED)
        self.create_subscription(PoseStamped, GOAL_TOPIC, self._on_goal, LATCHED)
        self.create_subscription(String, STATUS_TOPIC, self._on_status, LATCHED)
        self.create_timer(0.1, self._step)

    def _on_map(self, message: OccupancyGrid) -> None:
        info = message.info
        self._grid = GridMap(
            np.asarray(message.data, dtype=np.int8).reshape(
                info.height, info.width
            ),
            info.resolution,
            (info.origin.position.x, info.origin.position.y),
        )

    def _on_goal(self, message: PoseStamped) -> None:
        self._goal = (message.pose.position.x, message.pose.position.y)
        self._active = True
        self._request("new_goal")
        self._step()

    def _on_status(self, message: String) -> None:
        state = from_json(message)["state"]
        self._active = state == MissionState.NAVIGATING.value
        if not self._active:
            self._path = self._reason = None

    def _request(self, reason: str) -> None:
        self._reason = reason
        self._path = None
        self._requested_at = self.now()
        self._request_clock = time.perf_counter()

    def _step(self) -> None:
        fresh = self._surroundings.update()
        if fresh:
            self._layer.update(self._surroundings.obstacles(), self.now())
        if not self._active or self._grid is None or self._goal is None:
            return
        position = self._surroundings.position()
        if position is None:
            return
        if self._path is None and self._reason is None:
            self._request("new_goal")
        if self._reason is not None:
            self._plan(position)
        elif fresh:
            self._check_path(position)

    def _check_path(self, position) -> None:
        remaining = self._progress.remaining(position)
        point = find_blockage(
            remaining, self._surroundings.obstacles(), self._monitor_clearance
        )
        if not self._blocked.update(point is not None):
            return
        self._blocked.update(False)
        self._publish_path([])
        self.report(
            "path_blocked",
            f"Шлях заблоковано біля x={point[0]:.2f}, y={point[1]:.2f}; "
            f"до місця {distance(position, point):.2f} м",
            x=point[0], y=point[1],
        )
        self._request("blocked")

    def _plan(self, position) -> None:
        waited = self.now() - self._requested_at
        if self._reason == "blocked":
            if waited < self._replan_pause:
                return
            self._request_clock = time.perf_counter()
        plan = self._planner.plan(
            self._grid, self._layer.points(), position, self._goal
        )
        if plan is None:
            if waited > self._timeout:
                self._active = False
                self.report("plan_failed", "безпечного шляху до цілі не знайдено")
            return
        self._path = plan.points
        self._progress = PathProgress(plan.points)
        self._publish_path(plan.points)
        elapsed = (time.perf_counter() - self._request_clock) * 1000.0
        stats = {
            "t": self.now(),
            "reason": self._reason,
            "length": plan.length,
            "time_ms": elapsed,
            "expanded": plan.search.expanded,
            "straight_moves": plan.search.straight_moves,
            "diagonal_moves": plan.search.diagonal_moves,
            "turns": plan.turns,
            "points": plan.points,
        }
        self._stats_publisher.publish(to_json(stats))
        self._reason = None
        self.report(
            "plan_ready",
            f"Шлях побудовано ({stats['reason']}): {plan.length:.2f} м, "
            f"{elapsed:.1f} мс, розгорнуто {plan.search.expanded} клітин",
        )

    def _publish_path(self, points) -> None:
        message = Path()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped(header=message.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.position.z = 2.0
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self._path_publisher.publish(message)


def main():
    run_node(PlannerNode)
