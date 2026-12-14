"""Publish live delivery metrics as a text marker for RViz."""

import csv
import json
import math
import time
from pathlib import Path as FilePath

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker


def calculate_path_length(path: Path) -> float:
    """Return the length in metres of a path's consecutive poses."""
    return sum(
        math.hypot(
            second.pose.position.x - first.pose.position.x,
            second.pose.position.y - first.pose.position.y,
        )
        for first, second in zip(path.poses, path.poses[1:])
    )


def minimum_valid_range(scan: LaserScan) -> float | None:
    """Return the nearest finite LiDAR return, if the scan has one."""
    valid_ranges = (
        distance
        for distance in scan.ranges
        if math.isfinite(distance)
        and scan.range_min <= distance < scan.range_max
    )
    return min(valid_ranges, default=None)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert a quaternion to planar yaw in radians."""
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


class MissionDashboard(Node):
    """Collect path, odometry and LiDAR measurements for an RViz HUD."""

    def __init__(self) -> None:
        super().__init__('mission_dashboard')
        self.declare_parameter('recording_directory', '')
        recording_directory = str(
            self.get_parameter('recording_directory').value
        ).strip()
        self._summary_path: FilePath | None = None
        self._events_path: FilePath | None = None
        if recording_directory:
            output_directory = FilePath(recording_directory)
            output_directory.mkdir(parents=True, exist_ok=True)
            self._summary_path = output_directory / 'mission_summary.csv'
            self._events_path = output_directory / 'events.csv'
            self._initialize_csv(
                self._summary_path,
                [
                    'algorithm',
                    'status',
                    'start_sim_time_s',
                    'end_sim_time_s',
                    'duration_s',
                    'planned_path_m',
                    'distance_travelled_m',
                    'minimum_lidar_range_m',
                    'pose_frame',
                    'pose_x_m',
                    'pose_y_m',
                    'pose_yaw_rad',
                ],
            )
            self._initialize_csv(
                self._events_path,
                ['wall_time', 'source', 'event', 'reason', 'details'],
            )

        self._marker_publisher = self.create_publisher(
            Marker,
            '/mission_dashboard',
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self._event_publisher = self.create_publisher(
            String, '/mission_events', 20
        )
        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Path,
            '/dijkstra_path',
            lambda message: self._path_callback(message, 'Dijkstra'),
            path_qos,
        )
        self.create_subscription(
            Path,
            '/astar_path',
            lambda message: self._path_callback(message, 'A*'),
            path_qos,
        )
        self.create_subscription(
            Odometry, '/odom', self._odometry_callback, 10
        )
        self.create_subscription(
            LaserScan, '/scan', self._scan_callback, 10
        )
        self.create_subscription(
            String, '/mission_events', self._event_callback, 20
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._algorithm: str | None = None
        self._path_frame = 'map'
        self._planned_length = 0.0
        self._travelled_length = 0.0
        self._minimum_obstacle_distance: float | None = None
        self._mission_start_ns: int | None = None
        self._mission_end_ns: int | None = None
        self._goal_position: tuple[float, float] | None = None
        self._odometry_position: tuple[float, float] | None = None
        self._previous_position: tuple[float, float] | None = None
        self._odometry_yaw: float | None = None
        self._odometry_frame = 'odom'
        self._safety_status = 'EN ATTENTE'

        self.create_timer(0.2, self._publish_dashboard)
        self.get_logger().info(
            'RViz mission dashboard ready; waiting for an A* or Dijkstra path.'
        )

    def _path_callback(self, message: Path, algorithm: str) -> None:
        if not message.poses:
            return

        if (
            self._mission_start_ns is not None
            and self._mission_end_ns is None
        ):
            now_ns = self.get_clock().now().nanoseconds
            self._save_summary('interrupted', now_ns)
            self._publish_mission_event(
                'mission_interrupted',
                'A new planned path replaced the active mission.',
            )

        self._algorithm = algorithm
        self._path_frame = message.header.frame_id or 'map'
        self._planned_length = calculate_path_length(message)
        goal = message.poses[-1].pose.position
        self._goal_position = (goal.x, goal.y)
        self._travelled_length = 0.0
        self._minimum_obstacle_distance = None
        self._mission_start_ns = self.get_clock().now().nanoseconds
        self._mission_end_ns = None
        self._previous_position = self._odometry_position
        self._publish_mission_event(
            'mission_started',
            f'{algorithm} path planned at {self._planned_length:.2f} m.',
        )

        self.get_logger().info(
            f'{algorithm} mission started; planned path '
            f'{self._planned_length:.2f} m.'
        )

    def _odometry_callback(self, message: Odometry) -> None:
        position = message.pose.pose.position
        current_position = (position.x, position.y)
        if (
            self._mission_start_ns is not None
            and self._mission_end_ns is None
        ):
            previous = self._previous_position
            if previous is not None:
                self._travelled_length += math.dist(
                    previous, current_position
                )
            self._previous_position = current_position

        self._odometry_position = current_position
        self._odometry_frame = message.header.frame_id or 'odom'
        orientation = message.pose.pose.orientation
        self._odometry_yaw = quaternion_to_yaw(
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )

    def _scan_callback(self, message: LaserScan) -> None:
        if self._mission_start_ns is None or self._mission_end_ns is not None:
            return
        nearest = minimum_valid_range(message)
        if nearest is not None and (
            self._minimum_obstacle_distance is None
            or nearest < self._minimum_obstacle_distance
        ):
            self._minimum_obstacle_distance = nearest

    def _check_mission_complete(self, now_ns: int) -> None:
        if (
            self._mission_start_ns is None
            or self._mission_end_ns is not None
            or self._goal_position is None
            or self._travelled_length < 0.5
        ):
            return
        try:
            transform: TransformStamped = self._tf_buffer.lookup_transform(
                self._path_frame,
                'base_footprint',
                Time(),
            )
        except TransformException:
            return

        robot_position = transform.transform.translation
        distance_to_goal = math.dist(
            (robot_position.x, robot_position.y),
            self._goal_position,
        )
        if distance_to_goal <= 0.2:
            self._mission_end_ns = now_ns
            self._save_summary('completed', now_ns)
            self._publish_mission_event(
                'mission_completed',
                f'{self._algorithm} completed in '
                f'{self._elapsed_seconds(now_ns):.1f} s.',
            )
            self.get_logger().info(
                f'{self._algorithm} mission complete: '
                f'{self._elapsed_seconds(now_ns):.1f} s, '
                f'{self._travelled_length:.2f} m travelled, '
                f'{self._minimum_distance_text()} minimum LiDAR range.'
            )

    def _elapsed_seconds(self, now_ns: int) -> float:
        if self._mission_start_ns is None:
            return 0.0
        end_ns = self._mission_end_ns or now_ns
        return max(0.0, (end_ns - self._mission_start_ns) / 1e9)

    def _minimum_distance_text(self) -> str:
        if self._minimum_obstacle_distance is None:
            return 'unavailable'
        return f'{self._minimum_obstacle_distance:.2f} m'

    @staticmethod
    def _initialize_csv(path: FilePath, fieldnames: list[str]) -> None:
        if path.exists() and path.stat().st_size > 0:
            return
        with path.open('w', newline='', encoding='utf-8') as output:
            csv.DictWriter(output, fieldnames=fieldnames).writeheader()

    def _write_event_row(self, event: dict[str, object]) -> None:
        if self._events_path is None:
            return
        with self._events_path.open(
            'a', newline='', encoding='utf-8'
        ) as output:
            writer = csv.DictWriter(
                output,
                fieldnames=[
                    'wall_time',
                    'source',
                    'event',
                    'reason',
                    'details',
                ],
            )
            writer.writerow(
                {
                    'wall_time': event.get('wall_time', time.time()),
                    'source': event.get('source', 'unknown'),
                    'event': event.get('event', 'unspecified'),
                    'reason': event.get('reason', ''),
                    'details': event.get('details', ''),
                }
            )

    def _publish_mission_event(self, event: str, details: str) -> None:
        record: dict[str, object] = {
            'event': event,
            'source': 'mission_dashboard',
            'reason': '',
            'details': details,
            'wall_time': time.time(),
        }
        self._write_event_row(record)
        message = String()
        message.data = json.dumps(record)
        self._event_publisher.publish(message)

    def _event_callback(self, message: String) -> None:
        event = json.loads(message.data)
        if event.get('source') == 'mission_dashboard':
            return
        self._write_event_row(event)
        if event.get('event') == 'safety_stop':
            self._safety_status = f"ARRET: {event.get('reason', 'danger')}"
        elif event.get('event') == 'safety_resume':
            self._safety_status = 'NORMALE'

    def _save_summary(self, status: str, end_ns: int) -> None:
        if self._summary_path is None or self._mission_start_ns is None:
            return
        end_ns = max(end_ns, self._mission_start_ns)
        if self._odometry_position is None:
            pose_x = ''
            pose_y = ''
            pose_yaw = ''
        else:
            pose_x, pose_y = self._odometry_position
            pose_yaw = (
                self._odometry_yaw
                if self._odometry_yaw is not None
                else ''
            )
        with self._summary_path.open(
            'a', newline='', encoding='utf-8'
        ) as output:
            csv.DictWriter(
                output,
                fieldnames=[
                    'algorithm',
                    'status',
                    'start_sim_time_s',
                    'end_sim_time_s',
                    'duration_s',
                    'planned_path_m',
                    'distance_travelled_m',
                    'minimum_lidar_range_m',
                    'pose_frame',
                    'pose_x_m',
                    'pose_y_m',
                    'pose_yaw_rad',
                ],
            ).writerow(
                {
                    'algorithm': self._algorithm or '',
                    'status': status,
                    'start_sim_time_s': self._mission_start_ns / 1e9,
                    'end_sim_time_s': end_ns / 1e9,
                    'duration_s': (end_ns - self._mission_start_ns) / 1e9,
                    'planned_path_m': self._planned_length,
                    'distance_travelled_m': self._travelled_length,
                    'minimum_lidar_range_m': (
                        self._minimum_obstacle_distance
                        if self._minimum_obstacle_distance is not None
                        else ''
                    ),
                    'pose_frame': self._odometry_frame,
                    'pose_x_m': pose_x,
                    'pose_y_m': pose_y,
                    'pose_yaw_rad': pose_yaw,
                }
            )

    def close(self) -> None:
        """Persist a partial summary when a mission is stopped early."""
        if (
            self._mission_start_ns is not None
            and self._mission_end_ns is None
        ):
            now_ns = self.get_clock().now().nanoseconds
            self._save_summary('interrupted', now_ns)
            self._publish_mission_event(
                'mission_interrupted',
                'Mission process stopped before reaching its goal.',
            )

    def _dashboard_text(self, now_ns: int) -> str:
        if self._mission_start_ns is None:
            return (
                'TABLEAU DE BORD — LIVRAISON\n'
                'En attente d’un trajet A* ou Dijkstra'
            )

        elapsed = self._elapsed_seconds(now_ns)
        status = 'TERMINEE' if self._mission_end_ns is not None else 'EN COURS'
        if self._odometry_position is None or self._odometry_yaw is None:
            pose_text = 'en attente de /odom'
        else:
            x, y = self._odometry_position
            pose_text = (
                f'{self._odometry_frame}: x={x:.2f} m, y={y:.2f} m, '
                f'cap={math.degrees(self._odometry_yaw):.1f} deg'
            )

        return (
            f'TABLEAU DE BORD — {self._algorithm} ({status})\n'
            f'Temps mission: {elapsed:.1f} s\n'
            f'Trajet planifie: {self._planned_length:.2f} m\n'
            f'Distance parcourue (/odom): {self._travelled_length:.2f} m\n'
            f'Minimum LiDAR observe: {self._minimum_distance_text()}\n'
            f'Pose estimee: {pose_text}\n'
            f'Securite: {self._safety_status}'
        )

    def _publish_dashboard(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        self._check_mission_complete(now_ns)

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = now.to_msg()
        marker.ns = 'mission_dashboard'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = -9.5
        marker.pose.position.y = 9.0
        marker.pose.position.z = 0.3
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.32
        marker.color.r = 0.85
        marker.color.g = 1.0
        marker.color.b = 0.85
        marker.color.a = 1.0
        marker.text = self._dashboard_text(now_ns)
        marker.lifetime = Duration().to_msg()
        marker.frame_locked = True
        self._marker_publisher.publish(marker)


def main(args=None) -> None:
    """Run the live mission dashboard."""
    rclpy.init(args=args)
    node = MissionDashboard()
    try:
        rclpy.spin(node)
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
