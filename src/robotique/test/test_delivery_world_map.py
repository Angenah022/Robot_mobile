"""Tests for the map used by the autonomous delivery demonstration."""

from pathlib import Path

from robot_livreur.planner.astar import AStarPlanner
from robot_livreur.planner.dijkstra import DijkstraPlanner
from robot_livreur.planner.map_loader import load_occupancy_map


PROJECT_DIR = Path(__file__).resolve().parents[1]
MAP_YAML = PROJECT_DIR / 'maps' / 'delivery_world.yaml'


def test_dijkstra_connects_world_start_and_delivery_goal():
    """The map represents both markers and a collision-safe route."""
    occupancy_map = load_occupancy_map(MAP_YAML)
    start = occupancy_map.world_to_grid(-4.0, 3.0)
    goal = occupancy_map.world_to_grid(4.0, -3.0)

    assert occupancy_map.grid[start[1]][start[0]] == 0
    assert occupancy_map.grid[goal[1]][goal[0]] == 0

    result = DijkstraPlanner(allow_diagonal=True).find_path(
        occupancy_map.grid,
        start,
        goal,
    )

    assert result.path
    assert result.path[0] == start
    assert result.path[-1] == goal


def test_astar_connects_world_start_and_delivery_goal():
    """A* can independently plan the same collision-safe delivery route."""
    occupancy_map = load_occupancy_map(MAP_YAML)
    start = occupancy_map.world_to_grid(-4.0, 3.0)
    goal = occupancy_map.world_to_grid(4.0, -3.0)

    result = AStarPlanner(allow_diagonal=True).find_path(
        occupancy_map.grid,
        start,
        goal,
    )

    assert result.path
    assert result.path[0] == start
    assert result.path[-1] == goal
