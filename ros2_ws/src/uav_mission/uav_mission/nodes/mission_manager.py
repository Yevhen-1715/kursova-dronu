from dataclasses import fields

from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String

from ..core.mission import MissionController, MissionSettings, Observation
from ..core.route import load_route
from .autopilot import ArduPilotClient
from .common import (
    EVENT_TOPIC, GOAL_TOPIC, LATCHED, SAFETY_TOPIC, STATUS_TOPIC,
    MissionNode, Surroundings, from_json, run_node, to_json,
)


class MissionManager(MissionNode):
    def __init__(self):
        super().__init__("mission_manager")
        settings = MissionSettings(**{
            item.name: self.param(item.name, item.default)
            for item in fields(MissionSettings)
        })
        self._surroundings = Surroundings(self)
        self._autopilot = ArduPilotClient(self)
        self._controller = MissionController(
            load_route(self.param("route_file", "")), settings, self._autopilot,
            lambda text: self.report("mission", text),
        )
        self._tolerance = settings.tolerance
        self._status = None
        self._altitude = None
        self._map_received = False
        self._fault = None
        self._closing_at = None
        self._published_goal = None

        self._goal_publisher = self.create_publisher(
            PoseStamped, GOAL_TOPIC, LATCHED
        )
        self._status_publisher = self.create_publisher(
            String, STATUS_TOPIC, LATCHED
        )
        self.create_subscription(Status, "/ap/v1/status", self._on_status, 10)
        self.create_subscription(Odometry, "/odometry", self._on_odometry, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, LATCHED)
        self.create_subscription(String, SAFETY_TOPIC, self._on_safety, 10)
        self.create_subscription(String, EVENT_TOPIC, self._on_event, 50)
        self.create_timer(0.1, self._step)

    @property
    def done(self) -> bool:
        return self._closing_at is not None and self.now() >= self._closing_at

    def _on_status(self, message: Status) -> None:
        self._status = message

    def _on_odometry(self, message: Odometry) -> None:
        self._altitude = message.pose.pose.position.z

    def _on_map(self, _: OccupancyGrid) -> None:
        self._map_received = True

    def _on_safety(self, message: String) -> None:
        self._fault = from_json(message)["fault"]

    def _on_event(self, message: String) -> None:
        event = from_json(message)
        if event["event"] == "plan_failed":
            self._controller.abort(event["text"])

    def _step(self) -> None:
        if self._controller.finished:
            if self._closing_at is None:
                self._closing_at = self.now() + 2.0
            return
        status = self._status
        self._controller.step(Observation(
            now=self.now(),
            system_ready=(
                status is not None
                and self._altitude is not None
                and self._map_received
                and self._autopilot.ready()
            ),
            armed=bool(status and status.armed),
            flying=bool(status and status.flying),
            altitude=self._altitude or 0.0,
            position=self._surroundings.position(),
            fault=self._fault,
        ))
        self._publish_status()
        self._publish_goal()

    def _publish_goal(self) -> None:
        goal = self._controller.goal
        if goal is None or goal == self._published_goal:
            return
        self._published_goal = goal
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y = goal
        message.pose.orientation.w = 1.0
        self._goal_publisher.publish(message)

    def _publish_status(self) -> None:
        progress = self._controller.progress
        self._status_publisher.publish(to_json({
            "state": self._controller.state.value,
            "goal": progress.goal_index + 1,
            "targets": progress.targets,
            "errors": progress.errors,
            "failure": progress.failure,
            "tolerance": self._tolerance,
        }))


def main():
    run_node(MissionManager, lambda node: node.done)
