import argparse
import subprocess
import time

import rclpy
from std_msgs.msg import String

from ..core.geometry import distance
from ..core.mission import MissionState
from ..core.scenario import Obstacle, load_scenario
from .common import (
    LATCHED, STATUS_TOPIC, MissionNode, Surroundings, from_json, run_node,
)


def spawn(obstacle: Obstacle, world: str) -> bool:
    sdf = obstacle.to_sdf().replace('"', "'")
    result = subprocess.run(
        [
            "gz", "service", "-s", f"/world/{world}/create",
            "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000", "--req", f'sdf: "{sdf}"',
        ],
        capture_output=True, text=True, check=False,
    )
    return "true" in result.stdout


class ObstacleSpawner(MissionNode):
    def __init__(self):
        super().__init__("obstacle_spawner")
        self._world = self.param("world", "maze")
        self._waiting = list(load_scenario(self.param("scenario_file", "")))
        self._surroundings = Surroundings(self)
        self._navigating = False
        self._goal = None
        self._leg_start = None
        self.create_subscription(String, STATUS_TOPIC, self._on_status, LATCHED)
        self.create_timer(0.1, self._step)

    def _on_status(self, message: String) -> None:
        status = from_json(message)
        navigating = status["state"] == MissionState.NAVIGATING.value
        if navigating and not self._navigating:
            self._leg_start = self._surroundings.position()
        self._navigating, self._goal = navigating, status["goal"]

    def _step(self) -> None:
        position = self._surroundings.position()
        travelled = 0.0
        if position is not None and self._leg_start is not None:
            travelled = distance(position, self._leg_start)
        for obstacle in list(self._waiting):
            if not obstacle.should_appear(
                self._goal, self._navigating, travelled
            ):
                continue
            self._waiting.remove(obstacle)
            created = spawn(obstacle, self._world)
            text = "створено" if created else "НЕ створено"
            self.report(
                "obstacle_spawned" if created else "obstacle_error",
                f"Перешкоду {obstacle.name} {text}: "
                f"x={obstacle.x:g}, y={obstacle.y:g}",
                x=obstacle.x, y=obstacle.y,
            )


def main():
    run_node(ObstacleSpawner)


def spawn_once():
    parser = argparse.ArgumentParser(description="Створити перешкоду в Gazebo")
    parser.add_argument("x", type=float, help="координата X світу Gazebo, м")
    parser.add_argument("y", type=float, help="координата Y світу Gazebo, м")
    parser.add_argument("--name", help="назва моделі (типово унікальна)")
    parser.add_argument("--world", default="maze")
    arguments = parser.parse_args()
    name = arguments.name or f"manual_box_{time.strftime('%H%M%S')}"
    obstacle = Obstacle(name, arguments.x, arguments.y)

    rclpy.init()
    node = MissionNode("manual_obstacle")
    try:
        created = spawn(obstacle, arguments.world)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        text = "створено" if created else "НЕ створено"
        node.report(
            "obstacle_spawned" if created else "obstacle_error",
            f"Перешкоду {name} {text} вручну: x={obstacle.x:g}, y={obstacle.y:g}",
            x=obstacle.x, y=obstacle.y,
        )
        rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not created:
        raise SystemExit("Перешкоду не створено: перевірте, чи запущено Gazebo")
