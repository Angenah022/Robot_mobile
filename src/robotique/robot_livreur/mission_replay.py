"""Offline analysis and ROS 2 replay for recorded mission CSV journals."""

import argparse
import csv
import json
import math
import time
from pathlib import Path as FilePath

from nav_msgs.msg import Odometry, Path as ROSPath
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from visualization_msgs.msg import Marker


def read_status_rows(directory: FilePath) -> list[dict[str, str]]:
    """Read one mission status CSV."""
    path = directory / 'mission_status.csv'
    if not path.is_file():
        raise FileNotFoundError(f'Mission status not found: {path}')
    with path.open(newline='', encoding='utf-8') as source:
        return list(csv.DictReader(source))


def read_event_rows(directory: FilePath) -> list[dict[str, str]]:
    """Read mission events; an absent file is an empty replay."""
    path = directory / 'mission_events.csv'
    if not path.is_file():
        return []
    with path.open(newline='', encoding='utf-8') as source:
        return list(csv.DictReader(source))


def summarize_mission(directory: FilePath) -> dict[str, object]:
    """Compute localization-loss and event information for a mission."""
    status_rows = read_status_rows(directory)
    event_rows = read_event_rows(directory)
    lost_localization = [
        row
        for row in status_rows
        if row.get('localization_state') != 'OK'
        and row.get('pose_x_m')
        and row.get('pose_y_m')
    ]
    duration = 0.0
    if status_rows:
        try:
            duration = float(status_rows[-1].get(
                'mission_elapsed_s', '0'
            ))
        except ValueError:
            duration = 0.0

    first_lost = lost_localization[0] if lost_localization else None
    return {
        'directory': str(directory),
        'sample_count': len(status_rows),
        'event_count': len(event_rows),
        'duration_s': duration,
        'localization_loss_count': len(lost_localization),
        'first_localization_loss': first_lost,
        'events': event_rows,
    }


def print_mission_analysis(directory: FilePath) -> None:
    """Print a concise offline mission replay analysis."""
    summary = summarize_mission(directory)
    print(f'\nMission: {summary["directory"]}')
    print(f'Duree: {float(summary["duration_s"]):.2f} s')
    print(f'Echantillons: {summary["sample_count"]}')
    print(f'Evenements: {summary["event_count"]}')
    print(
        'Perte/etat localisation anormal: '
        f'{summary["localization_loss_count"]} echantillons'
    )

    first_lost = summary['first_localization_loss']
    if isinstance(first_lost, dict):
        print(
            'Premiere localisation perdue/perimee: '
            f't={float(first_lost.get("mission_elapsed_s", 0.0)):.2f} s, '
            f'position=({first_lost.get("pose_x_m", "N/D")}, '
            f'{first_lost.get("pose_y_m", "N/D")})'
        )

    events = summary['events']
    if events:
        print('Evenements:')
        for event in events:
            print(
                f'- t~{event.get("wall_time", "N/D")} '
                f'{event.get("event", "unspecified")} '
                f'[{event.get("reason", "")}] '
                f'{event.get("details", "")}'
            )


class MissionReplay(Node):
    """Replay recorded status samples over ROS 2 topics."""

    def __init__(self) -> None:
        super().__init__('mission_replay')
        self.declare_parameter('mission_directory', '')
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('loop', False)

        directory_text = str(
            self.get_parameter('mission_directory').value
        ).strip()
        if not directory_text:
            raise ValueError('mission_directory parameter is required')
        self._directory = FilePath(directory_text).expanduser()
        self._rows = read_status_rows(self._directory)
        self._events = read_event_rows(self._directory)
        if not self._rows:
            raise ValueError('The mission status file is empty')

        speed = float(self.get_parameter('speed').value)
        if speed <= 0.0:
            raise ValueError('Replay speed must be positive')
        self._speed = speed
        self._loop = bool(self.get_parameter('loop').value)
        self._index = 0
        self._event_index = 0
        self._path_points: list[PoseStamped] = []
        self._started_at = time.monotonic()
        self._event_base_wall_time: float | None = None
        if self._rows:
            try:
                self._event_base_wall_time = float(
                    self._rows[0].get('wall_time', '')
                )
            except (TypeError, ValueError):
                self._event_base_wall_time = None

        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._odom_publisher = self.create_publisher(
            Odometry, '/mission_replay/odom', 10
        )
        self._path_publisher = self.create_publisher(
            ROSPath, '/mission_replay/path', path_qos
        )
        self._event_publisher = self.create_publisher(
            String, '/mission_replay/events', 20
        )
        self._marker_publisher = self.create_publisher(
            Marker, '/mission_replay/status', path_qos
        )
        self.create_timer(0.05, self._publish_replay)

        self.get_logger().info(
            f'Replaying {len(self._rows)} samples from '
            f'{self._directory}'
        )

    def _publish_replay(self) -> None:
        if self._index >= len(self._rows):
            if self._loop:
                self._index = 0
                self._event_index = 0
                self._path_points = []
                self._started_at = time.monotonic()
            else:
                return

        elapsed = (time.monotonic() - self._started_at) * self._speed
        row = self._rows[self._index]
        try:
            target_elapsed = float(row.get(
                'mission_elapsed_s', '0'
            ))
        except ValueError:
            target_elapsed = float(self._index)
        if elapsed + 0.05 < target_elapsed:
            return

        now = self.get_clock().now()
        pose_x_text = row.get('pose_x_m', '')
        pose_y_text = row.get('pose_y_m', '')
        pose_yaw_text = row.get('pose_yaw_rad', '')
        pose_x = float(pose_x_text) if pose_x_text else 0.0
        pose_y = float(pose_y_text) if pose_y_text else 0.0
        pose_yaw = float(pose_yaw_text) if pose_yaw_text else 0.0

        odometry = Odometry()
        odometry.header.stamp = now.to_msg()
        odometry.header.frame_id = 'map'
        odometry.child_frame_id = 'base_footprint'
        odometry.pose.pose.position.x = pose_x
        odometry.pose.pose.position.y = pose_y
        odometry.pose.pose.orientation.z = math.sin(pose_yaw / 2.0)
        odometry.pose.pose.orientation.w = math.cos(pose_yaw / 2.0)
        self._odom_publisher.publish(odometry)

        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = 'map'
        pose.pose = odometry.pose.pose
        self._path_points.append(pose)
        path = ROSPath()
        path.header.stamp = now.to_msg()
        path.header.frame_id = 'map'
        path.poses = self._path_points[-500:]
        self._path_publisher.publish(path)

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = now.to_msg()
        marker.ns = 'mission_replay'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = pose_x
        marker.pose.position.y = pose_y
        marker.pose.position.z = 0.6
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.35
        marker.color.r = 1.0
        marker.color.g = 0.85
        marker.color.b = 0.2
        marker.color.a = 1.0
        marker.text = (
            'REJEU MISSION\n'
            f't={float(row.get("mission_elapsed_s", 0.0)):.2f} s\n'
            f'x={pose_x:.2f} m, y={pose_y:.2f} m\n'
            f'LiDAR={row.get("lidar_state", "N/D")}\n'
            f'Odom={row.get("odometry_state", "N/D")}\n'
            f'Localisation={row.get("localization_state", "N/D")}'
        )
        marker.lifetime.sec = 2
        self._marker_publisher.publish(marker)

        while self._event_index < len(self._events):
            event = self._events[self._event_index]
            try:
                event_wall_time = float(
                    event.get('wall_time', '')
                )
                if self._event_base_wall_time is not None:
                    event_elapsed = (
                        event_wall_time - self._event_base_wall_time
                    )
                else:
                    event_elapsed = 0.0
            except (TypeError, ValueError):
                event_elapsed = float(self._event_index)
            if event_elapsed > target_elapsed:
                break
            replay_event = dict(event)
            replay_event['replayed'] = True
            message = String()
            message.data = json.dumps(replay_event)
            self._event_publisher.publish(message)
            self._event_index += 1

        self._index += 1


def main(args: list[str] | None = None) -> None:
    """Analyze or replay one saved mission journal."""
    parser = argparse.ArgumentParser(
        description='Analyze and replay a saved mission CSV journal.'
    )
    parser.add_argument(
        'mission_directory',
        type=str,
        help='Folder containing mission_status.csv and mission_events.csv.',
    )
    parser.add_argument(
        '--replay',
        action='store_true',
        help='Publish the saved data in ROS 2 instead of printing only.',
    )
    parser.add_argument(
        '--speed',
        type=float,
        default=1.0,
        help='Replay speed multiplier.',
    )
    parser.add_argument(
        '--loop',
        action='store_true',
        help='Loop indefinitely.',
    )
    options = parser.parse_args(args)

    mission_directory = FilePath(
        options.mission_directory
    ).expanduser()
    print_mission_analysis(mission_directory)
    if not options.replay:
        return

    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            f'mission_directory:={mission_directory}',
            '-p',
            f'speed:={options.speed}',
            '-p',
            f'loop:={str(options.loop).lower()}',
        ]
    )
    node = MissionReplay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
