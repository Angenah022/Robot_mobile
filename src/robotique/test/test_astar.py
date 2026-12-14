"""Tests for the independent A* planner and ROS navigator."""

import math

import pytest

import rclpy

from robot_livreur.autonomy.astar_navigator import AStarNavigator
from robot_livreur.planner.astar import AStarPlanner, AStarResult
from robot_livreur.planner.dijkstra import DijkstraPlanner


def test_astar_matches_dijkstra_optimal_cost_on_open_grid():
    grid = [[0] * 30 for _ in range(30)]
    start = (0, 0)
    goal = (29, 29)

    astar_result = AStarPlanner().find_path(grid, start, goal)
    dijkstra_result = DijkstraPlanner().find_path(grid, start, goal)

    assert astar_result.path[0] == start
    assert astar_result.path[-1] == goal
    assert astar_result.total_cost == pytest.approx(
        dijkstra_result.total_cost
    )
    assert astar_result.expanded_nodes < dijkstra_result.expanded_nodes


def test_astar_does_not_cut_diagonal_obstacle_corners():
    result = AStarPlanner().find_path(
        [[0, 1], [1, 0]],
        (0, 0),
        (1, 1),
    )

    assert result.path == []
    assert result.total_cost is None


def test_astar_rejects_an_occupied_goal():
    with pytest.raises(ValueError, match='destination'):
        AStarPlanner().find_path(
            [[0, 1], [0, 0]],
            (0, 0),
            (1, 0),
        )


def test_astar_navigator_uses_its_own_node_and_path_topic():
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
        node = AStarNavigator()
        result = node._find_path(
            [[0, 0], [0, 0]],
            (0, 0),
            (1, 1),
        )

        assert node.get_name() == 'astar_navigator'
        assert node.get_parameter('path_topic').value == '/astar_path'
        assert node._pending_goal.pose.position.x == 4.0
        assert node._pending_goal.pose.position.y == 3.0
        assert isinstance(result, AStarResult)
        assert result.total_cost == pytest.approx(math.sqrt(2.0))
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
