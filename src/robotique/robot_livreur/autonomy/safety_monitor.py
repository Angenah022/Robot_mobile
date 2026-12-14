"""Gate robot velocity commands on LiDAR and localization health."""

import json
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def scan_sector_ranges(
    scan: LaserScan,
    direction: int,
    half_angle: float = math.pi / 4.0,
) -> tuple[int, list[float]]:
    """Return sample count and valid ranges in the commanded direction."""
    sample_count = 0
    valid_ranges = []
    for index, distance in enumerate(scan.ranges):
        angle = scan.angle_min + index * scan.angle_increment
        if direction == 1:
            target_angle = 0.0
        elif direction == -1:
            target_angle = math.pi
        else:
            target_angle = angle

        difference = math.atan2(
            math.sin(angle - target_angle),
            math.cos(angle - target_angle),
        )
        if direction and abs(difference) > half_angle:
            continue

        sample_count += 1
        if (
            math.isfinite(distance)
            and scan.range_min <= distance < scan.range_max
        ):
            valid_ranges.append(distance)

    return sample_count, valid_ranges


class SafetyMonitor(Node):
    """Stop forwarding velocity when a hazard or stale input is detected."""

    def __init__(self) -> None:
        super().__init__('safety_monitor')
        self.declare_parameter('obstacle_stop_distance', 0.5)
        self.declare_parameter('sensor_timeout', 1.0)
        self.declare_parameter('recovery_delay', 1.0)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/cmd_vel_safe')
        self.declare_parameter('lidar_fault', False)
        self.declare_parameter('odometry_fault', False)
        self.declare_parameter('localization_fault', False)

        self._obstacle_stop_distance = float(
            self.get_parameter('obstacle_stop_distance').value
        )
        self._sensor_timeout = float(
            self.get_parameter('sensor_timeout').value
        )
        self._recovery_delay = float(
            self.get_parameter('recovery_delay').value
        )
        self._command_timeout = float(
            self.get_parameter('command_timeout').value
        )
        if min(
            self._obstacle_stop_distance,
            self._sensor_timeout,
            self._recovery_delay,
            self._command_timeout,
        ) <= 0.0:
            raise ValueError('Safety thresholds and timeouts must be positive.')

        self._last_scan_time: float | None = None
        self._scan: LaserScan | None = None
        self._scan_valid = False
        self._last_odom_time: float | None = None
        self._odom_valid = False
        self._last_tf_time: float | None = None
        self._command: Twist | None = None
        self._last_command_time: float | None = None
        self._blocked = True
        self._block_reason = 'waiting_for_sensors'
        self._blocked_direction = 0
        self._clear_since: float | None = None
        self._command_timeout_reported = False

        self._safe_command_publisher = self.create_publisher(
            Twist, str(self.get_parameter('output_topic').value), 10
        )
        self._event_publisher = self.create_publisher(
            String, '/mission_events', 20
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter('input_topic').value),
            self._command_callback,
            10,
        )
        self.create_subscription(
            LaserScan, '/scan', self._scan_callback, 10
        )
        self.create_subscription(
            Odometry, '/odom', self._odometry_callback, 10
        )
        self.create_subscription(
            TFMessage, '/tf', self._tf_callback, 10
        )
        self.create_timer(0.05, self._publish_safe_command)
        self._publish_event(
            'safety_stop',
            'waiting_for_sensors',
            'Velocity output is disabled until LiDAR, odometry and TF are fresh.',
        )

    def _publish_event(
        self, event: str, reason: str, details: str
    ) -> None:
        message = String()
        message.data = json.dumps(
            {
                'event': event,
                'source': 'safety_monitor',
                'reason': reason,
                'details': details,
                'wall_time': time.time(),
            }
        )
        self._event_publisher.publish(message)
        if event == 'safety_stop':
            self.get_logger().error(f'Safety stop: {details}')
        else:
            self.get_logger().info(f'Safety state: {details}')

    def _command_callback(self, message: Twist) -> None:
        values = (
            message.linear.x,
            message.linear.y,
            message.linear.z,
            message.angular.x,
            message.angular.y,
            message.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            self._command = None
            self._last_command_time = None
            self._command_timeout_reported = False
            self._enter_stop(
                'invalid_velocity_command',
                'Non-finite velocity command received.',
            )
            return

        self._command = message
        self._last_command_time = time.monotonic()
        self._command_timeout_reported = False

    def _scan_callback(self, message: LaserScan) -> None:
        self._last_scan_time = time.monotonic()
        self._scan = message
        self._scan_valid = (
            bool(message.ranges)
            and math.isfinite(message.range_min)
            and math.isfinite(message.range_max)
            and 0.0 <= message.range_min < message.range_max
            and any(
                distance == math.inf
                or (
                    math.isfinite(distance)
                    and message.range_min <= distance <= message.range_max
                )
                for distance in message.ranges
            )
        )

    def _odometry_callback(self, message: Odometry) -> None:
        position = message.pose.pose.position
        values = (
            position.x,
            position.y,
            position.z,
            message.twist.twist.linear.x,
            message.twist.twist.angular.z,
        )
        self._odom_valid = (
            bool(message.header.frame_id)
            and bool(message.child_frame_id)
            and all(math.isfinite(value) for value in values)
        )
        if not self._odom_valid:
            self._last_odom_time = None
        else:
            self._last_odom_time = time.monotonic()

    def _tf_callback(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if (
                transform.header.frame_id == 'odom'
                and transform.child_frame_id == 'base_footprint'
            ):
                self._last_tf_time = time.monotonic()
                return

    def _input_issues(self, now: float) -> list[tuple[str, str]]:
        issues = []
        if bool(self.get_parameter('lidar_fault').value):
            issues.append(
                ('lidar_fault', 'LiDAR fault is forced for simulation.')
            )
        elif self._last_scan_time is None or (
            now - self._last_scan_time > self._sensor_timeout
        ):
            issues.append(('lidar_timeout', 'LiDAR data is missing or stale.'))
        elif not self._scan_valid:
            issues.append(('invalid_lidar', 'LiDAR scan contains no valid data.'))

        if bool(self.get_parameter('odometry_fault').value):
            issues.append(
                ('odometry_fault', 'Odometry fault is forced for simulation.')
            )
        elif self._last_odom_time is None or not self._odom_valid or (
            now - self._last_odom_time > self._sensor_timeout
        ):
            issues.append(
                ('odometry_timeout', 'Odometry data is missing or stale.')
            )
        if bool(self.get_parameter('localization_fault').value):
            issues.append(
                (
                    'localization_fault',
                    'Localization fault is forced for simulation.',
                )
            )
        elif self._last_tf_time is None or (
            now - self._last_tf_time > self._sensor_timeout
        ):
            issues.append(
                ('localization_tf_timeout', 'odom -> base_footprint TF is missing or stale.')
            )
        return issues

    def _current_command_is_fresh(self, now: float) -> bool:
        return (
            self._command is not None
            and self._last_command_time is not None
            and now - self._last_command_time <= self._command_timeout
        )

    def _check_obstacle(self, direction: int) -> tuple[bool, float | None]:
        if self._scan is None:
            return False, None
        sample_count, ranges = scan_sector_ranges(self._scan, direction)
        if sample_count == 0:
            self._enter_stop(
                'lidar_sector_unavailable',
                'LiDAR scan does not cover the direction of travel.',
            )
            return True, None

        nearest = min(ranges, default=None)
        if nearest is not None and nearest <= self._obstacle_stop_distance:
            self._enter_stop(
                'obstacle',
                f'Obstacle detected at {nearest:.2f} m; '
                f'stop distance is {self._obstacle_stop_distance:.2f} m.',
                direction,
            )
            return True, nearest
        return False, nearest

    def _enter_stop(
        self,
        reason: str,
        details: str,
        direction: int | None = None,
    ) -> None:
        self._clear_since = None
        if direction is not None:
            self._blocked_direction = direction
        if not self._blocked or self._block_reason != reason:
            self._publish_event('safety_stop', reason, details)
        self._blocked = True
        self._block_reason = reason

    def _publish_safe_command(self) -> None:
        now = time.monotonic()
        issues = self._input_issues(now)
        if issues:
            reason, details = issues[0]
            self._enter_stop(reason, details)
        else:
            command_is_fresh = self._current_command_is_fresh(now)
            direction = self._blocked_direction
            if command_is_fresh and self._command is not None:
                linear = self._command.linear.x
                if abs(linear) > 0.01:
                    direction = 1 if linear > 0.0 else -1
                    if not self._blocked:
                        self._blocked_direction = direction
                elif abs(self._command.angular.z) > 0.01:
                    direction = 0

            moving = (
                command_is_fresh
                and self._command is not None
                and (
                    abs(self._command.linear.x) > 0.01
                    or abs(self._command.angular.z) > 0.01
                )
            )
            if moving or self._blocked:
                obstacle_detected, _ = self._check_obstacle(direction)
            else:
                obstacle_detected = False

            if not obstacle_detected and self._blocked:
                if self._clear_since is None:
                    self._clear_since = now
                elif now - self._clear_since >= self._recovery_delay:
                    previous_reason = self._block_reason
                    self._blocked = False
                    self._block_reason = ''
                    self._clear_since = None
                    self._publish_event(
                        'safety_resume',
                        previous_reason,
                        'Inputs are healthy and the path has been clear '
                        f'for {self._recovery_delay:.1f} s.',
                    )

        if not self._current_command_is_fresh(now):
            if (
                self._command is not None
                and not self._command_timeout_reported
                and (
                    abs(self._command.linear.x) > 0.01
                    or abs(self._command.angular.z) > 0.01
                )
            ):
                self._publish_event(
                    'command_timeout',
                    'velocity_command_timeout',
                    'Velocity command stream stopped; publishing zero velocity.',
                )
                self._command_timeout_reported = True

        output = Twist()
        if not self._blocked and self._current_command_is_fresh(now):
            output = self._command
        self._safe_command_publisher.publish(output)


def main(args=None) -> None:
    """Run the fail-safe velocity gate."""
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
