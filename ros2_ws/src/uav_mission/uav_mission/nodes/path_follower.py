import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String

from ..core.mission import MissionState
from ..core.path_tracker import PathTracker, SpeedLimits, limit_change
from ..core.safety_rules import nearest_in_direction
from .common import (
    LATCHED, PATH_TOPIC, STATUS_TOPIC,
    MissionNode, Surroundings, from_json, run_node,
)

STOP = (0.0, 0.0)
CONTROLLED = (MissionState.NAVIGATING.value, MissionState.HOLDING.value)


class PathFollower(MissionNode):
    def __init__(self):
        super().__init__("path_follower")
        rate = self.param("rate", 20.0)
        self._limits = SpeedLimits(
            maximum=self.param("max_speed", 0.8),
            minimum=self.param("min_speed", 0.1),
            gain=self.param("speed_gain", 0.5),
            corner=self.param("corner_speed", 0.3),
            acceleration=self.param("acceleration", 0.8),
        )
        self._lookahead = self.param("lookahead", 0.4)
        self._stop_distance = self.param("stop_distance", 0.5)
        self._stop_angle = math.radians(self.param("stop_angle_deg", 35.0))
        self._altitude = self.param("altitude", 2.0)
        self._altitude_gain = self.param("altitude_gain", 0.5)
        self._status_timeout = self.param("status_timeout", 1.0)
        self._step_time = 1.0 / rate

        self._surroundings = Surroundings(self)
        self._tracker = None
        self._command = STOP
        self._height = None
        self._ground = None
        self._state = None
        self._status_at = -math.inf
        self._lidar_stop = False

        self._publisher = self.create_publisher(
            TwistStamped, "/ap/v1/cmd_vel", 10
        )
        self.create_subscription(Path, PATH_TOPIC, self._on_path, LATCHED)
        self.create_subscription(String, STATUS_TOPIC, self._on_status, LATCHED)
        self.create_subscription(Odometry, "/odometry", self._on_odometry, 10)
        self.create_timer(self._step_time, self._step)

    def _on_path(self, message: Path) -> None:
        points = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in message.poses
        ]
        self._tracker = None
        if len(points) >= 2:
            self._tracker = PathTracker(points, self._limits, self._lookahead)
        else:
            self._command = STOP

    def _on_status(self, message: String) -> None:
        self._state = from_json(message)["state"]
        self._status_at = self.now()
        if self._state != MissionState.NAVIGATING.value:
            self._tracker = None
            self._command = STOP

    def _on_odometry(self, message: Odometry) -> None:
        self._height = message.pose.pose.position.z
        if self._ground is None:
            self._ground = self._height

    def _step(self) -> None:
        self._surroundings.update()
        alive = self.now() - self._status_at <= self._status_timeout
        if self._state not in CONTROLLED or not alive:
            return
        self._command = self._next_command()
        self._publish(self._command)

    def _next_command(self):
        position = self._surroundings.position()
        if self._tracker is None or position is None:
            return STOP
        target = self._tracker.velocity(position)
        if self._obstacle_ahead(target):
            return STOP
        step = self._limits.acceleration * self._step_time
        return limit_change(self._command, target, step)

    def _obstacle_ahead(self, direction) -> bool:
        gap = nearest_in_direction(
            self._surroundings.relative_obstacles(), direction, self._stop_angle
        )
        blocked = gap < self._stop_distance
        if blocked and not self._lidar_stop:
            self.report(
                "lidar_stop", f"Зупинка: перешкода попереду за {gap:.2f} м"
            )
        self._lidar_stop = blocked
        return blocked

    def _publish(self, velocity) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.twist.linear.x, message.twist.linear.y = velocity
        if self._height is not None:
            error = self._altitude - (self._height - self._ground)
            climb = self._altitude_gain * error
            message.twist.linear.z = max(-0.3, min(0.3, climb))
        self._publisher.publish(message)


def main():
    run_node(PathFollower)
