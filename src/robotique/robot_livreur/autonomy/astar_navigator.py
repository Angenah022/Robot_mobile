"""Run A* planning through the shared Nav2 path follower."""

import rclpy

from robot_livreur.autonomy.grid_navigator import GridPathNavigator
from robot_livreur.planner.astar import AStarPlanner, AStarResult


class AStarNavigator(GridPathNavigator):
    """Use A* for each goal, then follow it with Nav2."""

    def __init__(self) -> None:
        super().__init__(
            node_name='astar_navigator',
            algorithm_name='A*',
            default_path_topic='/astar_path',
        )

    def _find_path(
        self,
        grid: list[list[int]],
        start: tuple[int, int],
        destination: tuple[int, int],
    ) -> AStarResult:
        return AStarPlanner(allow_diagonal=True).find_path(
            grid,
            start,
            destination,
        )


def main(args=None) -> None:
    """Run the A* navigation node."""
    rclpy.init(args=args)
    node = AStarNavigator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
