import math

from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String

from ..core.safety_rules import (
    Debounce, SafetyLimits, find_fault, nearest_obstacle,
)
from .common import (
    LATCHED, SAFETY_TOPIC, MissionNode, Surroundings, finite, run_node, to_json,
)


class SafetyMonitor(MissionNode):
    def __init__(self):
        super().__init__("safety_monitor")
        self._limits = SafetyLimits(
            data_timeouts={
                "одометрія": self.param("odometry_timeout", 1.0),
                "LiDAR": self.param("lidar_timeout", 1.5),
                "TF": self.param("tf_timeout", 1.5),
                "карта": self.param("map_timeout", 20.0),
            },
            critical_distance=self.param("critical_distance", 0.35),
        )
        self._confirmed = Debounce(self.param("fault_cycles", 3))
        self._surroundings = Surroundings(self)
        self._nearest = math.inf
        self._odometry_at = None
        self._map_at = None
        self._publisher = self.create_publisher(String, SAFETY_TOPIC, 10)
        self.create_subscription(Odometry, "/odometry", self._on_odometry, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, LATCHED)
        self.create_timer(0.1, self._step)

    def _on_odometry(self, _: Odometry) -> None:
        self._odometry_at = self.now()

    def _on_map(self, _: OccupancyGrid) -> None:
        self._map_at = self.now()

    def _step(self) -> None:
        if self._surroundings.update():
            self._nearest = nearest_obstacle(
                self._surroundings.relative_obstacles()
            )
        self._surroundings.position()
        stamps = {
            "одометрія": self._odometry_at,
            "LiDAR": self._surroundings.scan_stamp,
            "TF": self._surroundings.pose_stamp,
            "карта": self._map_at,
        }
        fault = find_fault(stamps, self.now(), self._nearest, self._limits)
        confirmed = self._confirmed.update(fault is not None)
        self._publisher.publish(to_json({
            "fault": fault if confirmed else None,
            "nearest": finite(self._nearest),
        }))


def main():
    run_node(SafetyMonitor)
