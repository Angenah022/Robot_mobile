"""Navigate autonomously to frontiers in the live Cartographer map."""

import math
import time

from action_msgs.msg import GoalStatus

from nav2_msgs.action import NavigateToPose

from nav_msgs.msg import OccupancyGrid

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time

from robot_livreur.autonomy.frontier import (
    cell_center_to_world,
    detect_frontier_clusters,
)

from tf2_ros import Buffer, TransformException, TransformListener


class FrontierExplorer(Node):
    """Choose reachable map frontiers and send Nav2 navigation goals."""

    def __init__(self) -> None:
        """Initialize the frontier selector and Nav2 action client."""
        super().__init__('frontier_explorer')
        self.declare_parameter('min_x', -9.0)
        self.declare_parameter('max_x', 9.0)
        self.declare_parameter('min_y', -9.0)
        self.declare_parameter('max_y', 9.0)
        self.declare_parameter('minimum_frontier_cells', 3)
        self.declare_parameter('no_frontier_cycles', 60)
        self.declare_parameter('server_wait_timeout', 120.0)

        self._bounds = (
            float(self.get_parameter('min_x').value),
            float(self.get_parameter('max_x').value),
            float(self.get_parameter('min_y').value),
            float(self.get_parameter('max_y').value),
        )
        self._minimum_frontier_cells = int(
            self.get_parameter('minimum_frontier_cells').value
        )
        self._no_frontier_limit = int(
            self.get_parameter('no_frontier_cycles').value
        )
        self._server_wait_timeout = float(
            self.get_parameter('server_wait_timeout').value
        )

        self._map: OccupancyGrid | None = None
        self._visited_goals: list[tuple[float, float]] = []
        self._active_goal = False
        self._empty_cycles = 0
        self._started_at = time.monotonic()
        self.finished = False
        self.success = False

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._action_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose'
        )
        self.create_subscription(
            OccupancyGrid, '/map', self._map_callback, 10
        )
        self._timer = self.create_timer(1.0, self._explore)

    def _map_callback(self, message: OccupancyGrid) -> None:
        self._map = message

    def _robot_position(self) -> tuple[float, float] | None:
        try:
            transform = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time()
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        return translation.x, translation.y

    def _in_bounds(self, x: float, y: float) -> bool:
        min_x, max_x, min_y, max_y = self._bounds
        return min_x <= x <= max_x and min_y <= y <= max_y

    def _was_visited(self, x: float, y: float) -> bool:
        return any(
            math.hypot(x - visited_x, y - visited_y) < 0.4
            for visited_x, visited_y in self._visited_goals
        )

    def _next_goal(
        self, robot_x: float, robot_y: float
    ) -> tuple[float, float] | None:
        if self._map is None:
            return None

        info = self._map.info
        width = info.width
        height = info.height
        clusters = detect_frontier_clusters(
            self._map.data,
            width,
            height,
            minimum_size=self._minimum_frontier_cells,
        )

        origin_orientation = info.origin.orientation
        yaw = math.atan2(
            2.0 * (
                origin_orientation.w * origin_orientation.z
                + origin_orientation.x * origin_orientation.y
            ),
            1.0 - 2.0 * (
                origin_orientation.y ** 2 + origin_orientation.z ** 2
            ),
        )
        origin = (info.origin.position.x, info.origin.position.y, yaw)
        candidates: list[tuple[float, float, float]] = []
        outside_bounds = 0
        too_close = 0
        already_visited = 0

        for cluster in clusters:
            for cell in cluster:
                world_x, world_y = cell_center_to_world(
                    cell, height, info.resolution, origin
                )
                distance = math.hypot(world_x - robot_x, world_y - robot_y)
                if not self._in_bounds(world_x, world_y):
                    outside_bounds += 1
                    continue
                if distance < 0.5:
                    too_close += 1
                    continue
                if self._was_visited(world_x, world_y):
                    already_visited += 1
                    continue
                candidates.append((distance, world_x, world_y))

        if not candidates:
            if self._empty_cycles == 0:
                self.get_logger().warning(
                    'No eligible frontier: '
                    f'map={width}x{height}, '
                    f'frontier_clusters={len(clusters)}, '
                    f'frontier_cells={sum(map(len, clusters))}, '
                    f'robot=({robot_x:.2f}, {robot_y:.2f}), '
                    f'outside_bounds={outside_bounds}, too_close={too_close}, '
                    f'already_visited={already_visited}.'
                )
            return None

        _, goal_x, goal_y = min(candidates)
        return goal_x, goal_y

    def _send_goal(self, goal_x: float, goal_y: float) -> None:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y

        robot_position = self._robot_position()
        if robot_position is None:
            return

        yaw = math.atan2(
            goal_y - robot_position[1],
            goal_x - robot_position[0],
        )
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._active_goal = True
        self.get_logger().info(
            f'Navigating to frontier ({goal_x:.2f}, {goal_y:.2f}).'
        )
        future = self._action_client.send_goal_async(goal)
        future.add_done_callback(
            lambda result: self._goal_response(result, goal_x, goal_y)
        )

    def _goal_response(self, future, goal_x: float, goal_y: float) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning('Nav2 rejected the frontier goal.')
            self._mark_goal_done(goal_x, goal_y)
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda result: self._goal_result(result, goal_x, goal_y)
        )

    def _goal_result(self, future, goal_x: float, goal_y: float) -> None:
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Frontier reached.')
        else:
            self.get_logger().warning(
                f'Frontier navigation ended with status {result.status}.'
            )
        self._mark_goal_done(goal_x, goal_y)

    def _mark_goal_done(self, goal_x: float, goal_y: float) -> None:
        self._visited_goals.append((goal_x, goal_y))
        self._active_goal = False

    def _explore(self) -> None:
        if self.finished:
            return
        if self._map is None or not any(
            value >= 0 for value in self._map.data
        ):
            if time.monotonic() - self._started_at > self._server_wait_timeout:
                self._finish(
                    False,
                    'Timed out waiting for a usable Cartographer map.',
                )
            return
        if not self._action_client.server_is_ready():
            if time.monotonic() - self._started_at > self._server_wait_timeout:
                self._finish(
                    False,
                    'Nav2 NavigateToPose action is unavailable.',
                )
            return
        if self._active_goal:
            return

        robot_position = self._robot_position()
        if robot_position is None:
            return

        next_goal = self._next_goal(*robot_position)
        if next_goal is None:
            self._empty_cycles += 1
            if self._empty_cycles >= self._no_frontier_limit:
                self._finish(
                    True,
                    'No remaining frontiers inside the configured exploration '
                    'bounds.',
                )
            return

        self._empty_cycles = 0
        self._send_goal(*next_goal)

    def _finish(self, success: bool, message: str) -> None:
        self.success = success
        self.finished = True
        if success:
            self.get_logger().info(message)
        else:
            self.get_logger().error(message)


def main() -> None:
    """Run autonomous frontier exploration until its boundary is covered."""
    rclpy.init()
    node = FrontierExplorer()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.success:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
