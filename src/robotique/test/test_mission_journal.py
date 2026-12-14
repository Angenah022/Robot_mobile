"""Tests for mission runtime CSV journaling."""

import csv
import json

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from std_msgs.msg import String

from robot_livreur.autonomy.mission_journal import MissionJournal


def test_journal_writes_sensor_status_events_and_summary(tmp_path):
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            f'output_directory:={tmp_path}',
            '-p',
            'algorithm:=Dijkstra',
        ]
    )
    node = MissionJournal()
    odometry = Odometry()
    odometry.header.frame_id = 'odom'
    odometry.child_frame_id = 'base_footprint'
    odometry.pose.pose.position.x = 1.25
    odometry.pose.pose.position.y = -2.5
    odometry.pose.pose.orientation.w = 1.0
    command = Twist()
    command.linear.x = 0.05
    event = {
        'event': 'safety_stop',
        'source': 'safety_monitor',
        'reason': 'obstacle',
        'details': 'Obstacle detected.',
    }

    try:
        node._odometry_callback(odometry)
        node._cmd_vel_callback(command)
        node._event_callback(String(data=json.dumps(event)))
        node._write_status()
        node.close()

        with (tmp_path / 'mission_status.csv').open(
            newline='', encoding='utf-8'
        ) as source:
            status = next(csv.DictReader(source))
        with (tmp_path / 'mission_events.csv').open(
            newline='', encoding='utf-8'
        ) as source:
            events = list(csv.DictReader(source))
        with (tmp_path / 'mission_summary.csv').open(
            newline='', encoding='utf-8'
        ) as source:
            summary = next(csv.DictReader(source))

        assert status['pose_x_m'] == '1.25'
        assert status['pose_y_m'] == '-2.5'
        assert status['lidar_state'] == 'LOST'
        assert status['cmd_vel_x'] == '0.05'
        assert any(row['event'] == 'safety_stop' for row in events)
        assert summary['algorithm'] == 'Dijkstra'
        assert float(summary['duration_s']) >= 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()
