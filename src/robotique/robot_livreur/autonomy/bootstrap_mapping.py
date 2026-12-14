"""Safely move until Cartographer receives a useful LiDAR return."""

import math
import time

from geometry_msgs.msg import Twist

from nav_msgs.msg import OccupancyGrid, Odometry

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import LaserScan

from tf2_ros import Buffer, TransformException, TransformListener


class MappingBootstrap(Node):
    """Seed the live map without requiring keyboard teleoperation."""

    def __init__(self) -> None:
        """Initialize the sensors, safe velocity publisher, and watchdog."""
        super().__init__('mapping_bootstrap')
        self.declare_parameter('bootstrap_speed', 0.05)
        self.declare_parameter('max_forward_distance', 2.8)
        self.declare_parameter('safe_stop_distance', 0.6)
        self.declare_parameter('startup_timeout', 120.0)
        self.declare_parameter('map_timeout', 45.0)

        self._speed = float(self.get_parameter('bootstrap_speed').value)
        self._max_distance = float(
            self.get_parameter('max_forward_distance').value
        )
        self._safe_stop_distance = float(
            self.get_parameter('safe_stop_distance').value
        )
        self._startup_timeout = float(
            self.get_parameter('startup_timeout').value
        )
        self._map_timeout = float(self.get_parameter('map_timeout').value)

        self._velocity_publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )
        self.create_subscription(LaserScan, '/scan', self._scan_callback, 10)
        self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.create_subscription(
            OccupancyGrid, '/map', self._map_callback, 10
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._scan: LaserScan | None = None
        self._start_xy: tuple[float, float] | None = None
        self._odom_xy: tuple[float, float] | None = None
        self._map_ready = False
        self._waiting_for_map_since: float | None = None
        self._started_at = time.monotonic()
        self.finished = False
        self.success = False
        self._timer = self.create_timer(0.1, self._step)

        self.get_logger().info(
            'Waiting for odometry and LiDAR before starting the safe map seed.'
        )

    def _scan_callback(self, message: LaserScan) -> None:
        self._scan = message

    def _map_callback(self, message: OccupancyGrid) -> None:
        self._map_ready = any(value >= 0 for value in message.data)

    def _minimum_front_range(self) -> float | None:
        if self._scan is None:
            return None

        ranges = []
        for index, distance in enumerate(self._scan.ranges):
            angle = self._scan.angle_min + index * self._scan.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) > math.radians(35):
                continue
            if (
                math.isfinite(distance)
                and self._scan.range_min < distance < self._scan.range_max
            ):
                ranges.append(distance)

        return min(ranges) if ranges else None

    def _distance_from_start(self) -> float:
        if self._start_xy is None or self._odom_xy is None:
            return 0.0
        return math.hypot(
            self._odom_xy[0] - self._start_xy[0],
            self._odom_xy[1] - self._start_xy[1],
        )

    def _set_odom_xy(self, message: Odometry) -> None:
        position = message.pose.pose.position
        self._odom_xy = (position.x, position.y)

    def _publish_velocity(self, linear_x: float) -> None:
        message = Twist()
        message.linear.x = linear_x
        self._velocity_publisher.publish(message)

    def _finish(self, success: bool, message: str) -> None:
        self._publish_velocity(0.0)
        self.success = success
        self.finished = True
        if success:
            self.get_logger().info(message)
        else:
            self.get_logger().error(message)

    def _step(self) -> None:
        if self.finished:
            return

        now = time.monotonic()
        if now - self._started_at > self._startup_timeout:
            self._finish(
                False,
                'Timed out waiting for the LiDAR, odometry, or initial map.',
            )
            return

        if self._scan is None or self._start_xy is None:
            self._publish_velocity(0.0)
            return

        front_range = self._minimum_front_range()
        if front_range is not None:
            if front_range <= self._safe_stop_distance:
                self._finish(
                    False,
                    'A close obstacle is ahead; refusing the '
                    'mapping bootstrap.',
                )
                return

            if self._waiting_for_map_since is None:
                self._waiting_for_map_since = now
                self.get_logger().info(
                    'LiDAR return detected; stopping and waiting for '
                    "Cartographer's map and map-to-odom transform."
                )

        if self._waiting_for_map_since is not None:
            self._publish_velocity(0.0)
            if self._map_ready:
                try:
                    self._tf_buffer.lookup_transform(
                        'map', 'odom', Time()
                    )
                except TransformException:
                    pass
                else:
                    self._finish(
                        True,
                        'Initial map and map-to-odom transform are ready.',
                    )
                    return

            if now - self._waiting_for_map_since > self._map_timeout:
                self._finish(
                    False,
                    'Cartographer did not publish a usable map and '
                    'map-to-odom transform after the LiDAR return.',
                )
            return

        if self._distance_from_start() >= self._max_distance:
            self._finish(
                False,
                'No forward LiDAR return within the safe bootstrap distance.',
            )
            return

        self._publish_velocity(self._speed)

    def _odom_callback(self, message: Odometry) -> None:
        self._set_odom_xy(message)
        if self._start_xy is None:
            self._start_xy = self._odom_xy


def main() -> None:
    """Run the map bootstrap and report failure through the process status."""
    rclpy.init()
    node = MappingBootstrap()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.success:
            raise SystemExit(1)
    finally:
        node._publish_velocity(0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
