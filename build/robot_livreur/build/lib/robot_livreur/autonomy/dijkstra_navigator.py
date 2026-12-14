"""Run Dijkstra planning through the shared Nav2 path follower."""

import rclpy

from robot_livreur.autonomy.grid_navigator import GridPathNavigator
from robot_livreur.planner.dijkstra import DijkstraPlanner, DijkstraResult


class DijkstraNavigator(GridPathNavigator):
    """Use Dijkstra for each goal, then follow it with Nav2."""

    def __init__(self) -> None:
        super().__init__(
            node_name='dijkstra_navigator',
            algorithm_name='Dijkstra',
            default_path_topic='/dijkstra_path',
        )

    def _find_path(
        self,
        grid: list[list[int]],
        start: tuple[int, int],
        destination: tuple[int, int],
    ) -> DijkstraResult:
        return DijkstraPlanner(allow_diagonal=True).find_path(
            grid,
            start,
            destination,
        )


def main(args=None) -> None:
    """Run the Dijkstra navigation node."""
    rclpy.init(args=args)
    node = DijkstraNavigator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
