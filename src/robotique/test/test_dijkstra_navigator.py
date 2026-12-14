"""Tests for converting ROS maps and Dijkstra paths."""

from concurrent.futures import Future
import math
import time
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState

from nav_msgs.msg import OccupancyGrid

import pytest

import rclpy

from robot_livreur.autonomy.dijkstra_navigator import DijkstraNavigator
from robot_livreur.autonomy.grid_navigator import (
    create_nav_path,
    occupancy_grid_to_map,
)
from robot_livreur.planner.dijkstra import DijkstraPlanner


def test_node_accepts_use_sim_time_override():
    """ROS predeclares use_sim_time when a launch override is provided."""
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = None
    try:
        node = DijkstraNavigator()
        assert node.get_parameter('use_sim_time').value is True
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_node_queues_configured_automatic_goal():
    """Launch-configured delivery goals enter the normal Dijkstra pipeline."""
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'auto_goal:=true',
            '-p',
            'auto_goal_x:=4.0',
            '-p',
            'auto_goal_y:=3.0',
        ]
    )
    node = None
    try:
        node = DijkstraNavigator()
        assert node._pending_goal is not None
        assert node._pending_goal.header.frame_id == 'map'
        assert node._pending_goal.pose.position.x == 4.0
        assert node._pending_goal.pose.position.y == 3.0
        assert node._pending_goal.pose.orientation.w == 0.0
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_node_keeps_goal_queued_until_controller_is_active():
    """An inactive FollowPath controller must not consume the pending goal."""
    rclpy.init()
    node = DijkstraNavigator()
    goal = PoseStamped()
    response = GetState.Response()
    response.current_state.id = State.PRIMARY_STATE_INACTIVE
    future = Future()
    future.set_result(response)
    try:
        node._pending_goal = goal
        node._controller_state_check_pending = True

        node._controller_state_response(future)

        assert node._pending_goal is goal
        assert not node._controller_state_check_pending
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_rejected_nav2_goal_is_requeued():
    rclpy.init()
    node = DijkstraNavigator()
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    future = Future()
    future.set_result(SimpleNamespace(accepted=False))
    try:
        node._active_destination = goal
        node._active_goal = True

        node._goal_response(future)

        assert node._pending_goal is goal
        assert not node._active_goal
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    'topic',
    ['/goal_pose', '/move_base_simple/goal'],
)
def test_node_receives_rviz_goal_on_supported_topics(topic):
    """Both the standard and legacy RViz goal topics reach the navigator."""
    rclpy.init()
    node = DijkstraNavigator()
    sender = rclpy.create_node('dijkstra_goal_test_publisher')
    publisher = sender.create_publisher(PoseStamped, topic, 10)
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.pose.orientation.w = 1.0
    try:
        deadline = time.monotonic() + 2.0
        while node._pending_goal is None and time.monotonic() < deadline:
            publisher.publish(goal)
            rclpy.spin_once(node, timeout_sec=0.05)

        assert node._pending_goal is not None
        assert node._pending_goal.header.frame_id == 'map'
    finally:
        sender.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_occupancy_grid_conversion_preserves_world_row_order():
    """ROS bottom-up rows become the image-oriented planner grid."""
    message = OccupancyGrid()
    message.info.width = 2
    message.info.height = 2
    message.info.resolution = 0.05
    message.info.origin.orientation.w = 1.0
    message.data = [0, 100, -1, 50]

    occupancy_map = occupancy_grid_to_map(message)

    assert occupancy_map.grid == [[1, 1], [0, 1]]
    assert occupancy_map.free_cells == 1
    assert occupancy_map.occupied_cells == 1
    assert occupancy_map.unknown_cells == 2


def test_occupancy_grid_conversion_rejects_malformed_data():
    """A truncated ROS map is reported instead of silently misplanned."""
    message = OccupancyGrid()
    message.info.width = 2
    message.info.height = 2
    message.info.resolution = 0.05
    message.data = [0, 0]

    with pytest.raises(ValueError, match='data length'):
        occupancy_grid_to_map(message)


def test_created_path_has_map_frame_and_world_coordinates():
    """Dijkstra cells are converted to poses for Nav2 FollowPath."""
    message = OccupancyGrid()
    message.info.width = 3
    message.info.height = 2
    message.info.resolution = 1.0
    message.info.origin.position.x = 2.0
    message.info.origin.position.y = 3.0
    message.info.origin.orientation.w = 1.0
    message.data = [0] * 6
    occupancy_map = occupancy_grid_to_map(message)
    start = occupancy_map.world_to_grid(2.5, 3.5)
    goal_cell = occupancy_map.world_to_grid(4.5, 4.5)
    result = DijkstraPlanner().find_path(
        occupancy_map.grid, start, goal_cell
    )
    goal = PoseStamped()
    goal.pose.position.x = 4.5
    goal.pose.position.y = 4.5
    goal.pose.orientation.w = 1.0

    path = create_nav_path(
        occupancy_map,
        result.path,
        goal,
        'map',
        goal.header.stamp,
    )

    assert path.header.frame_id == 'map'
    assert len(path.poses) == len(result.path)
    assert path.poses[0].pose.position.x == 2.5
    assert path.poses[0].pose.position.y == 3.5
    assert path.poses[-1].pose.position.x == 4.5
    assert path.poses[-1].pose.position.y == 4.5
    assert math.isclose(path.poses[-1].pose.orientation.w, 1.0)


def test_created_path_uses_approach_heading_when_goal_yaw_is_unspecified():
    """A position-only target inherits the direction of the final path edge."""
    message = OccupancyGrid()
    message.info.width = 2
    message.info.height = 2
    message.info.resolution = 1.0
    message.info.origin.orientation.w = 1.0
    message.data = [0] * 4
    occupancy_map = occupancy_grid_to_map(message)
    start = occupancy_map.world_to_grid(0.5, 0.5)
    destination = occupancy_map.world_to_grid(1.5, 1.5)
    result = DijkstraPlanner().find_path(
        occupancy_map.grid,
        start,
        destination,
    )
    goal = PoseStamped()
    goal.pose.position.x = 1.5
    goal.pose.position.y = 1.5
    goal.pose.orientation.w = 0.0

    path = create_nav_path(
        occupancy_map,
        result.path,
        goal,
        'map',
        goal.header.stamp,
    )

    orientation = path.poses[-1].pose.orientation
    yaw = math.atan2(
        2.0 * orientation.w * orientation.z,
        1.0 - 2.0 * orientation.z ** 2,
    )
    assert math.isclose(yaw, math.pi / 4.0)
