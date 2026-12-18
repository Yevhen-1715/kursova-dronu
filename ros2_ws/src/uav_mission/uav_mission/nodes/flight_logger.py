import csv
import json
from pathlib import Path as FilePath

import numpy as np
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String

from ..core.flight_metrics import FlightMetrics
from ..core.geometry import distance
from ..core.mission import TERMINAL, MissionState
from ..core.safety_rules import nearest_obstacle
from .common import (
    EVENT_TOPIC, LATCHED, PLAN_STATS_TOPIC, STATUS_TOPIC,
    MissionNode, Surroundings, finite, from_json, run_node,
)

COLUMNS = (
    "t", "state", "goal", "x", "y", "z", "map_x", "map_y",
    "cmd_x", "cmd_y", "speed", "nearest",
)
GROUND_STATES = ("WAITING_FOR_SYSTEM", "PREARM_CHECK", "SETTING_GUIDED", "ARMING")
TERMINAL_NAMES = tuple(state.value for state in TERMINAL)


class FlightLogger(MissionNode):
    def __init__(self):
        super().__init__("flight_logger")
        self._folder = FilePath(self.param("output_dir", "results/last"))
        self._folder.mkdir(parents=True, exist_ok=True)
        self._run_info = json.loads(self.param("run_info", "{}"))
        self._telemetry = (self._folder / "telemetry.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self._events = (self._folder / "events.jsonl").open(
            "w", encoding="utf-8"
        )
        self._writer = csv.writer(self._telemetry)
        self._writer.writerow(COLUMNS)

        self._surroundings = Surroundings(self)
        self._metrics = FlightMetrics()
        self._odometry = None
        self._start = None
        self._status = None
        self._map = None
        self._command = (0.0, 0.0)
        self._nearest = float("inf")
        self._true_errors = []
        self.done = False

        self.create_subscription(Odometry, "/odometry", self._on_odometry, 10)
        self.create_subscription(
            TwistStamped, "/ap/v1/cmd_vel", self._on_command, 10
        )
        self.create_subscription(String, STATUS_TOPIC, self._on_status, LATCHED)
        self.create_subscription(String, EVENT_TOPIC, self._on_event, 50)
        self.create_subscription(
            String, PLAN_STATS_TOPIC, self._on_plan, 10
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, LATCHED)
        self.create_timer(0.2, self._step)

    def _on_odometry(self, message: Odometry) -> None:
        self._odometry = message
        point = message.pose.pose.position
        self._metrics.add_position((point.x, point.y))

    def _on_command(self, message: TwistStamped) -> None:
        self._command = (message.twist.linear.x, message.twist.linear.y)

    def _on_map(self, message: OccupancyGrid) -> None:
        self._map = message

    def _on_event(self, message: String) -> None:
        self._events.write(message.data + "\n")

    def _on_plan(self, message: String) -> None:
        plan = from_json(message)
        plan["goal"] = self._status["goal"] if self._status else None
        self._metrics.add_plan(plan)
        self._save_map(f"plan_{len(self._metrics.plans)}.npz")

    def _on_status(self, message: String) -> None:
        status = from_json(message)
        previous = self._status["state"] if self._status else None
        state = status["state"]
        if state in GROUND_STATES:
            if self._odometry is not None:
                self._start = self._odometry.pose.pose.position
        elif previous != state:
            self._on_stage(previous, state, status)
        self._status = status
        if state in TERMINAL_NAMES and not self.done:
            self._metrics.finish(self.now())
            self._save()
            self.done = True

    def _on_stage(self, previous, state, status) -> None:
        if state == MissionState.TAKING_OFF.value:
            self._metrics.start(self.now())
        if previous == MissionState.HOLDING.value and self._start is not None:
            passed = len(status["errors"]) - 1
            offsets = self._run_info["route"]
            if 0 <= passed < len(offsets):
                dx, dy = offsets[passed]
                point = self._odometry.pose.pose.position
                self._true_errors.append(distance(
                    (point.x, point.y), (self._start.x - dx, self._start.y - dy)
                ))

    def _step(self) -> None:
        if self._odometry is None or self._status is None:
            return
        if self._surroundings.update():
            self._nearest = nearest_obstacle(
                self._surroundings.relative_obstacles()
            )
            self._metrics.add_obstacle_distance(self._nearest)
        position = self._surroundings.position() or (None, None)
        point = self._odometry.pose.pose.position
        speed = self._odometry.twist.twist.linear
        self._writer.writerow([
            round(self.now(), 3), self._status["state"], self._status["goal"],
            point.x, point.y, point.z, *position, *self._command,
            (speed.x ** 2 + speed.y ** 2) ** 0.5, finite(self._nearest),
        ])

    def _save(self) -> None:
        summary = {
            **self._run_info,
            "tolerance": self._status["tolerance"],
            "result": self._status["state"],
            "failure": self._status["failure"],
            "errors": self._status["errors"],
            "odometry_errors": self._true_errors,
            **self._metrics.summary(),
            "start": [self._start.x, self._start.y] if self._start else None,
            "targets": self._status["targets"],
            "plans": self._metrics.plans,
        }
        with (self._folder / "summary.json").open("w", encoding="utf-8") as file:
            json.dump(summary, file, ensure_ascii=False, indent=2)
        self._save_map("map.npz")
        self.get_logger().info(f"Показники збережено: {self._folder}")

    def _save_map(self, name: str) -> None:
        if self._map is None:
            return
        info = self._map.info
        np.savez_compressed(
            self._folder / name,
            data=np.asarray(self._map.data, dtype=np.int8).reshape(
                info.height, info.width
            ),
            resolution=info.resolution,
            origin=(info.origin.position.x, info.origin.position.y),
        )

    def close(self) -> None:
        self._telemetry.close()
        self._events.close()


def main():
    run_node(FlightLogger, lambda node: node.done)
