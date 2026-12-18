import json
import math
from typing import Dict, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.geometry import Point
from ..core.obstacle_layer import scan_to_points

GOAL_TOPIC = "/mission/goal"
STATUS_TOPIC = "/mission/status"
EVENT_TOPIC = "/mission/events"
PATH_TOPIC = "/mission/path"
PLAN_STATS_TOPIC = "/mission/plan_stats"
SAFETY_TOPIC = "/mission/safety"

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def to_json(data: Dict) -> String:
    return String(data=json.dumps(data, ensure_ascii=False))


def from_json(message: String) -> Dict:
    return json.loads(message.data)


def rotation_matrix(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class MissionNode(Node):
    def __init__(self, name: str):
        super().__init__(
            name,
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self._event_publisher = self.create_publisher(String, EVENT_TOPIC, 50)

    def param(self, name: str, default):
        return self.declare_parameter(name, default).value

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def report(self, event: str, text: str, **data) -> None:
        self.get_logger().info(text)
        self._event_publisher.publish(to_json({
            "t": self.now(), "node": self.get_name(), "event": event,
            "text": text, **data,
        }))


class Surroundings:
    def __init__(self, node: MissionNode):
        self._node = node
        self._map_frame = node.param("map_frame", "map")
        self._base_frame = node.param("base_frame", "base_link")
        self._min_height = node.param("min_obstacle_height", 0.5)
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)
        self._pending: Optional[LaserScan] = None
        self._cloud = np.empty((0, 3))
        self._center = (0.0, 0.0)
        self.scan_stamp: Optional[float] = None
        self.pose_stamp: Optional[float] = None
        node.create_subscription(LaserScan, "/scan", self._on_scan, SENSOR)

    def _on_scan(self, message: LaserScan) -> None:
        self._pending = message

    def position(self) -> Optional[Point]:
        transform = self._lookup(self._base_frame, Time())
        if transform is None:
            return None
        self.pose_stamp = Time.from_msg(transform.header.stamp).nanoseconds * 1e-9
        shift = transform.transform.translation
        return shift.x, shift.y

    def update(self) -> bool:
        scan = self._pending
        if scan is None:
            return False
        stamp = Time.from_msg(scan.header.stamp)
        sensor = self._lookup(scan.header.frame_id, stamp)
        if sensor is None:
            return False
        self._pending = None
        shift = sensor.transform.translation
        points = scan_to_points(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max - 0.05,
        )
        rotation = rotation_matrix(sensor.transform.rotation)
        cloud = points @ rotation.T + [shift.x, shift.y, shift.z]
        limit = min(self._min_height, shift.z - 0.1)
        self._cloud = cloud[cloud[:, 2] > limit]
        self._center = (shift.x, shift.y)
        self.scan_stamp = stamp.nanoseconds * 1e-9
        return True

    def obstacles(self) -> np.ndarray:
        return self._cloud[:, :2]

    def relative_obstacles(self) -> np.ndarray:
        return self.obstacles() - np.asarray(self._center)

    def _lookup(self, frame: str, stamp: Time):
        try:
            return self._buffer.lookup_transform(self._map_frame, frame, stamp)
        except TransformException:
            return None


def run_node(factory, done=lambda node: False) -> None:
    rclpy.init()
    node = factory()
    try:
        while rclpy.ok() and not done(node):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        close = getattr(node, "close", None)
        if close is not None:
            close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def finite(value: float) -> Optional[float]:
    return value if math.isfinite(value) else None
