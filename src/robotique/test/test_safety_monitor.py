"""Tests for the robot safety monitor and its directional LiDAR checks."""

import math
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import LaserScan

from robot_livreur.autonomy.safety_monitor import (
    SafetyMonitor,
    scan_sector_ranges,
)
from tf2_msgs.msg import TFMessage


def make_scan(front_distance: float = math.inf) -> LaserScan:
    scan = LaserScan()
    scan.angle_min = -math.pi
    scan.angle_increment = math.pi / 180.0
    scan.range_min = 0.12
    scan.range_max = 3.5
    scan.ranges = [math.inf] * 361
    scan.ranges[180] = front_distance
    return scan


def test_scan_sector_checks_only_the_direction_of_travel():
    scan = make_scan()
    scan.ranges[180] = 0.3
    scan.ranges[0] = 0.2

    forward_samples, forward_ranges = scan_sector_ranges(scan, 1)
    rear_samples, rear_ranges = scan_sector_ranges(scan, -1)

    assert forward_samples > 0
    assert forward_ranges == pytest.approx([0.3])
    assert rear_samples > 0
    assert rear_ranges == pytest.approx([0.2])


def test_monitor_stops_for_an_obstacle_and_resumes_after_clearance():
    rclpy.init()
    monitor = SafetyMonitor()
    odometry = Odometry()
    odometry.header.frame_id = 'odom'
    odometry.child_frame_id = 'base_footprint'
    transform = TransformStamped()
    transform.header.frame_id = 'odom'
    transform.child_frame_id = 'base_footprint'
    command = Twist()
    command.linear.x = 0.1
    try:
        monitor._scan_callback(make_scan(0.4))
        monitor._odometry_callback(odometry)
        monitor._tf_callback(TFMessage(transforms=[transform]))
        monitor._command_callback(command)

        monitor._publish_safe_command()
        assert monitor._blocked
        assert monitor._block_reason == 'obstacle'

        monitor._scan_callback(make_scan())
        monitor._clear_since = time.monotonic() - 2.0
        monitor._publish_safe_command()

        assert not monitor._blocked
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_monitor_blocks_when_localization_tf_becomes_stale():
    rclpy.init()
    monitor = SafetyMonitor()
    try:
        now = time.monotonic()
        monitor._last_scan_time = now
        monitor._scan_valid = True
        monitor._last_odom_time = now
        monitor._odom_valid = True
        monitor._last_tf_time = now - 2.0

        issues = monitor._input_issues(now)

        assert any(reason == 'localization_tf_timeout' for reason, _ in issues)
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_invalid_command_is_cleared_instead_of_reusing_old_motion():
    rclpy.init()
    monitor = SafetyMonitor()
    valid_command = Twist()
    valid_command.linear.x = 0.2
    invalid_command = Twist()
    invalid_command.linear.x = float('nan')
    try:
        monitor._command_callback(valid_command)
        assert monitor._command is valid_command

        monitor._command_callback(invalid_command)

        assert monitor._command is None
        assert monitor._last_command_time is None
        assert monitor._block_reason == 'invalid_velocity_command'
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_monitor_rejects_nonfinite_odometry():
    rclpy.init()
    monitor = SafetyMonitor()
    odometry = Odometry()
    odometry.header.frame_id = 'odom'
    odometry.child_frame_id = 'base_footprint'
    odometry.pose.pose.position.x = float('nan')
    try:
        monitor._odometry_callback(odometry)

        assert not monitor._odom_valid
        assert monitor._last_odom_time is None
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_forced_lidar_fault_is_reported():
    rclpy.init(
        args=['--ros-args', '-p', 'lidar_fault:=true']
    )
    monitor = SafetyMonitor()
    try:
        now = time.monotonic()
        monitor._last_scan_time = now
        monitor._scan_valid = True
        issues = monitor._input_issues(now)

        assert any(reason == 'lidar_fault' for reason, _ in issues)
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_forced_odometry_and_localization_faults_are_reported():
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'odometry_fault:=true',
            '-p',
            'localization_fault:=true',
        ]
    )
    monitor = SafetyMonitor()
    try:
        now = time.monotonic()
        monitor._last_scan_time = now
        monitor._scan_valid = True
        monitor._last_odom_time = now
        monitor._odom_valid = True
        monitor._last_tf_time = now
        issues = monitor._input_issues(now)

        assert any(reason == 'odometry_fault' for reason, _ in issues)
        assert any(
            reason == 'localization_fault'
            for reason, _ in issues
        )
    finally:
        monitor.destroy_node()
        rclpy.shutdown()
