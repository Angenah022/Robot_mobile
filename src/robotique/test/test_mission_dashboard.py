"""Tests for the live mission dashboard metric helpers."""

import csv
import json
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import pytest
import rclpy

from robot_livreur.autonomy.mission_dashboard import (
    calculate_path_length,
    minimum_valid_range,
    MissionDashboard,
    quaternion_to_yaw,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def test_calculate_path_length_sums_consecutive_pose_distances():
    path = Path()
    for x, y in ((0.0, 0.0), (3.0, 0.0), (3.0, 4.0)):
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        path.poses.append(pose)

    assert calculate_path_length(path) == 7.0


def test_minimum_valid_range_ignores_invalid_lidar_returns():
    scan = LaserScan()
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = [float('inf'), 0.05, 2.4, 0.7, float('nan'), 10.0]

    assert minimum_valid_range(scan) == pytest.approx(0.7)


def test_quaternion_to_yaw_returns_planar_heading():
    yaw = math.pi / 2.0
    assert math.isclose(
        quaternion_to_yaw(
            0.0,
            0.0,
            math.sin(yaw / 2.0),
            math.cos(yaw / 2.0),
        ),
        yaw,
    )


def test_travelled_distance_stops_increasing_after_mission_completion():
    rclpy.init()
    node = MissionDashboard()
    node._mission_start_ns = 1
    node._mission_end_ns = 2
    node._travelled_length = 3.0
    node._previous_position = (0.0, 0.0)
    message = Odometry()
    message.pose.pose.position.x = 4.0

    try:
        node._odometry_callback(message)
        assert node._travelled_length == 3.0
        assert node._odometry_position == (4.0, 0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_dashboard_writes_mission_summary_and_safety_events(tmp_path):
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            f'recording_directory:={tmp_path}',
        ]
    )
    node = MissionDashboard()
    node._algorithm = 'A*'
    node._mission_start_ns = 1_000_000_000
    node._mission_end_ns = 3_000_000_000
    node._planned_length = 4.5
    node._travelled_length = 5.0
    node._minimum_obstacle_distance = 0.6
    node._odometry_position = (1.0, 2.0)
    node._odometry_yaw = 0.25
    event = {
        'event': 'safety_stop',
        'source': 'safety_monitor',
        'reason': 'obstacle',
        'details': 'Obstacle detected.',
    }

    try:
        node._save_summary('completed', 3_000_000_000)
        node._event_callback(String(data=json.dumps(event)))

        with (tmp_path / 'mission_summary.csv').open(
            newline='', encoding='utf-8'
        ) as source:
            summary = next(csv.DictReader(source))
        with (tmp_path / 'events.csv').open(
            newline='', encoding='utf-8'
        ) as source:
            logged_event = next(csv.DictReader(source))

        assert summary['algorithm'] == 'A*'
        assert summary['duration_s'] == '2.0'
        assert summary['distance_travelled_m'] == '5.0'
        assert logged_event['event'] == 'safety_stop'
        assert logged_event['reason'] == 'obstacle'
    finally:
        node.destroy_node()
        rclpy.shutdown()
