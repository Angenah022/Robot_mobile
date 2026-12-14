"""Record mission events, sensor state, position and timing to CSV."""

import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


class MissionJournal(Node):
    """Write runtime data and safety events to one mission folder."""

    def __init__(self) -> None:
        super().__init__('mission_journal')
        self.declare_parameter('algorithm', 'Unknown')
        self.declare_parameter('output_directory', '')
        self.declare_parameter('sample_period', 1.0)
        self.declare_parameter('sensor_timeout', 1.0)

        algorithm = str(self.get_parameter('algorithm').value)
        directory = str(
            self.get_parameter('output_directory').value
        ).strip()
        if not directory:
            stamp = datetime.now().astimezone().strftime(
                '%Y%m%d_%H%M%S'
            )
            directory = str(
                Path.home()
                / 'robot_livreur_ws'
                / 'logs'
                / f'{algorithm.lower().replace("*", "star")}_{stamp}'
            )

        self._output_directory = Path(directory)
        self._output_directory.mkdir(parents=True, exist_ok=True)
        self._events_path = self._output_directory / 'mission_events.csv'
        self._status_path = self._output_directory / 'mission_status.csv'
        self._summary_path = (
            self._output_directory / 'mission_summary.csv'
        )

        self._initialize_csv(
            self._events_path,
            ['wall_time', 'source', 'event', 'reason', 'details'],
        )
        self._initialize_csv(
            self._status_path,
            [
                'wall_time',
                'mission_elapsed_s',
                'pose_x_m',
                'pose_y_m',
                'pose_yaw_rad',
                'lidar_state',
                'odometry_state',
                'localization_state',
                'minimum_lidar_range_m',
                'cmd_vel_x',
            ],
        )
        self._initialize_csv(
            self._summary_path,
            [
                'algorithm',
                'start_wall_time',
                'end_wall_time',
                'duration_s',
                'last_pose_x_m',
                'last_pose_y_m',
                'last_pose_yaw_rad',
                'lidar_state',
                'odometry_state',
                'localization_state',
                'minimum_lidar_range_m',
            ],
        )

        self._algorithm = algorithm
        self._last_scan_time: float | None = None
        self._last_odom_time: float | None = None
        self._last_tf_time: float | None = None
        self._pose: tuple[float, float, float] | None = None
        self._minimum_lidar_range: float | None = None
        self._mission_start = time.monotonic()
        self._mission_closed = False
        self._last_cmd_vel_x = 0.0

        self.create_subscription(
            Odometry, '/odom', self._odometry_callback, 10
        )
        self.create_subscription(
            LaserScan, '/scan', self._scan_callback, 10
        )
        self.create_subscription(TFMessage, '/tf', self._tf_callback, 10)
        self.create_subscription(
            String, '/mission_events', self._event_callback, 20
        )
        self.create_subscription(
            Twist, '/cmd_vel_safe', self._cmd_vel_callback, 10
        )

        sample_period = float(
            self.get_parameter('sample_period').value
        )
        if sample_period <= 0.0:
            raise ValueError('sample_period must be positive')
        self.create_timer(sample_period, self._write_status)

        self._write_event(
            'mission_journal_started',
            'mission_journal',
            '',
            f'Journal directory: {self._output_directory}',
        )
        self.get_logger().info(
            f'Mission journal ready: {self._output_directory}'
        )

    @staticmethod
    def _initialize_csv(path: Path, fieldnames: list[str]) -> None:
        if path.exists() and path.stat().st_size > 0:
            return
        with path.open('w', newline='', encoding='utf-8') as output:
            csv.DictWriter(output, fieldnames=fieldnames).writeheader()

    def _odometry_callback(self, message: Odometry) -> None:
        now = time.monotonic()
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        self._pose = (position.x, position.y, yaw)
        self._last_odom_time = now

    def _scan_callback(self, message: LaserScan) -> None:
        self._last_scan_time = time.monotonic()
        valid_ranges = [
            value
            for value in message.ranges
            if math.isfinite(value)
            and message.range_min <= value < message.range_max
        ]
        if valid_ranges:
            nearest = min(valid_ranges)
            if (
                self._minimum_lidar_range is None
                or nearest < self._minimum_lidar_range
            ):
                self._minimum_lidar_range = nearest

    def _tf_callback(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if (
                transform.header.frame_id == 'odom'
                and transform.child_frame_id == 'base_footprint'
            ):
                self._last_tf_time = time.monotonic()
                return

    def _cmd_vel_callback(self, message: Twist) -> None:
        self._last_cmd_vel_x = message.linear.x

    def _sensor_state(
        self,
        last_time: float | None,
    ) -> str:
        timeout = float(
            self.get_parameter('sensor_timeout').value
        )
        if last_time is None:
            return 'LOST'
        if time.monotonic() - last_time > timeout:
            return 'STALE'
        return 'OK'

    def _event_callback(self, message: String) -> None:
        try:
            event = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            self._write_event(
                'invalid_event',
                'mission_journal',
                'malformed_payload',
                str(message.data),
            )
            return
        if not isinstance(event, dict):
            return
        self._write_event(
            str(event.get('event', 'unspecified')),
            str(event.get('source', 'unknown')),
            str(event.get('reason', '')),
            str(event.get('details', '')),
        )

    def _write_event(
        self,
        event: str,
        source: str,
        reason: str,
        details: str,
    ) -> None:
        with self._events_path.open(
            'a', newline='', encoding='utf-8'
        ) as output:
            csv.DictWriter(
                output,
                fieldnames=[
                    'wall_time',
                    'source',
                    'event',
                    'reason',
                    'details',
                ],
            ).writerow(
                {
                    'wall_time': time.time(),
                    'source': source,
                    'event': event,
                    'reason': reason,
                    'details': details,
                }
            )

    def _write_status(self) -> None:
        lidar_state = self._sensor_state(self._last_scan_time)
        odometry_state = self._sensor_state(self._last_odom_time)
        localization_state = self._sensor_state(self._last_tf_time)
        elapsed = max(0.0, time.monotonic() - self._mission_start)
        pose_x = pose_y = pose_yaw = ''
        if self._pose is not None:
            pose_x, pose_y, pose_yaw = self._pose

        with self._status_path.open(
            'a', newline='', encoding='utf-8'
        ) as output:
            csv.DictWriter(
                output,
                fieldnames=[
                    'wall_time',
                    'mission_elapsed_s',
                    'pose_x_m',
                    'pose_y_m',
                    'pose_yaw_rad',
                    'lidar_state',
                    'odometry_state',
                    'localization_state',
                    'minimum_lidar_range_m',
                    'cmd_vel_x',
                ],
            ).writerow(
                {
                    'wall_time': time.time(),
                    'mission_elapsed_s': elapsed,
                    'pose_x_m': pose_x,
                    'pose_y_m': pose_y,
                    'pose_yaw_rad': pose_yaw,
                    'lidar_state': lidar_state,
                    'odometry_state': odometry_state,
                    'localization_state': localization_state,
                    'minimum_lidar_range_m': (
                        self._minimum_lidar_range
                        if self._minimum_lidar_range is not None
                        else ''
                    ),
                    'cmd_vel_x': self._last_cmd_vel_x,
                }
            )

    def close(self) -> None:
        if self._mission_closed:
            return
        self._mission_closed = True
        elapsed = max(0.0, time.monotonic() - self._mission_start)
        pose_x = pose_y = pose_yaw = ''
        if self._pose is not None:
            pose_x, pose_y, pose_yaw = self._pose
        with self._summary_path.open(
            'a', newline='', encoding='utf-8'
        ) as output:
            csv.DictWriter(
                output,
                fieldnames=[
                    'algorithm',
                    'start_wall_time',
                    'end_wall_time',
                    'duration_s',
                    'last_pose_x_m',
                    'last_pose_y_m',
                    'last_pose_yaw_rad',
                    'lidar_state',
                    'odometry_state',
                    'localization_state',
                    'minimum_lidar_range_m',
                ],
            ).writerow(
                {
                    'algorithm': self._algorithm,
                    'start_wall_time': time.time() - elapsed,
                    'end_wall_time': time.time(),
                    'duration_s': elapsed,
                    'last_pose_x_m': pose_x,
                    'last_pose_y_m': pose_y,
                    'last_pose_yaw_rad': pose_yaw,
                    'lidar_state': self._sensor_state(
                        self._last_scan_time
                    ),
                    'odometry_state': self._sensor_state(
                        self._last_odom_time
                    ),
                    'localization_state': self._sensor_state(
                        self._last_tf_time
                    ),
                    'minimum_lidar_range_m': (
                        self._minimum_lidar_range
                        if self._minimum_lidar_range is not None
                        else ''
                    ),
                }
            )
        self._write_event(
            'mission_journal_closed',
            'mission_journal',
            '',
            f'Duration: {elapsed:.2f} s',
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionJournal()
    try:
        rclpy.spin(node)
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
