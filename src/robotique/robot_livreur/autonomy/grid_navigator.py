"""Shared ROS 2 map-to-Nav2 path-following infrastructure."""

from abc import ABC, abstractmethod
import math
from typing import Protocol

from action_msgs.msg import GoalStatus

from builtin_interfaces.msg import Time as TimeMessage

from geometry_msgs.msg import PoseStamped, Quaternion

from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState

from nav2_msgs.action import FollowPath

from nav_msgs.msg import OccupancyGrid, Path

from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time

from robot_livreur.planner.map_loader import OccupancyMap

from tf2_ros import Buffer, TransformException, TransformListener


def occupancy_grid_to_map(
    message: OccupancyGrid,
    free_threshold: float = 0.196,
    occupied_threshold: float = 0.65,
) -> OccupancyMap:
    """Convert a ROS occupancy grid to the planner's image-oriented grid."""
    info = message.info
    width = info.width
    height = info.height
    if width <= 0 or height <= 0:
        raise ValueError('Occupancy grid dimensions must be positive.')
    if len(message.data) != width * height:
        raise ValueError('Occupancy data length does not match dimensions.')
    if not 0.0 <= free_threshold < occupied_threshold <= 1.0:
        raise ValueError('Occupancy thresholds are invalid.')
    if info.resolution <= 0.0:
        raise ValueError('Occupancy grid resolution must be positive.')

    grid: list[list[int]] = []
    free_cells = 0
    occupied_cells = 0
    unknown_cells = 0

    for image_row in range(height):
        occupancy_row = height - image_row - 1
        start = occupancy_row * width
        row: list[int] = []
        for value in message.data[start:start + width]:
            if value < 0:
                row.append(1)
                unknown_cells += 1
                continue
            if value > 100:
                raise ValueError(
                    'Occupancy values must be between -1 and 100.'
                )

            probability = value / 100.0
            if probability < free_threshold:
                row.append(0)
                free_cells += 1
            elif probability > occupied_threshold:
                row.append(1)
                occupied_cells += 1
            else:
                row.append(1)
                unknown_cells += 1
        grid.append(row)

    orientation = info.origin.orientation
    yaw = math.atan2(
        2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        ),
        1.0 - 2.0 * (
            orientation.y ** 2 + orientation.z ** 2
        ),
    )
    origin = (
        info.origin.position.x,
        info.origin.position.y,
        yaw,
    )

    return OccupancyMap(
        grid=grid,
        resolution=info.resolution,
        origin=origin,
        free_cells=free_cells,
        occupied_cells=occupied_cells,
        unknown_cells=unknown_cells,
    )


def create_nav_path(
    occupancy_map: OccupancyMap,
    grid_path: list[tuple[int, int]],
    goal: PoseStamped,
    frame_id: str,
    stamp: TimeMessage,
) -> Path:
    """Convert grid cells into a timestamped Nav2 path."""
    if not grid_path:
        raise ValueError('Cannot create a ROS path from an empty route.')

    world_points = [
        occupancy_map.grid_to_world(column, row)
        for column, row in grid_path
    ]
    path = Path()
    path.header.frame_id = frame_id
    path.header.stamp = stamp

    for index, (world_x, world_y) in enumerate(world_points):
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = stamp
        pose.pose.position.x = world_x
        pose.pose.position.y = world_y

        if index + 1 < len(world_points):
            next_x, next_y = world_points[index + 1]
            yaw = math.atan2(next_y - world_y, next_x - world_x)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
        elif _has_orientation(goal.pose.orientation):
            pose.pose.orientation = goal.pose.orientation
        elif index > 0:
            previous_x, previous_y = world_points[index - 1]
            yaw = math.atan2(world_y - previous_y, world_x - previous_x)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
        else:
            pose.pose.orientation.w = 1.0

        path.poses.append(pose)

    path.poses[-1].pose.position.x = goal.pose.position.x
    path.poses[-1].pose.position.y = goal.pose.position.y
    return path


def _has_orientation(orientation: Quaternion) -> bool:
    return any(
        abs(value) > 1e-9
        for value in (
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
    )


class GridSearchResult(Protocol):
    """Common result shape returned by grid search algorithms."""

    path: list[tuple[int, int]]
    total_cost: float | None


class GridPathNavigator(Node, ABC):
    """Plan a grid path and execute it with the shared Nav2 controller."""

    def __init__(
        self,
        node_name: str,
        algorithm_name: str,
        default_path_topic: str,
    ) -> None:
        """Create subscriptions, TF support, and the FollowPath client."""
        super().__init__(node_name)
        self._algorithm_name = algorithm_name
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter(
            'legacy_goal_topic', '/move_base_simple/goal'
        )
        self.declare_parameter('path_topic', default_path_topic)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('free_threshold', 0.196)
        self.declare_parameter('occupied_threshold', 0.65)
        self.declare_parameter('controller_id', 'FollowPath')
        self.declare_parameter('goal_checker_id', 'goal_checker')
        self.declare_parameter('progress_checker_id', 'progress_checker')
        self.declare_parameter('auto_goal', False)
        self.declare_parameter('auto_goal_x', 0.0)
        self.declare_parameter('auto_goal_y', 0.0)

        self._map_frame = str(self.get_parameter('map_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._free_threshold = float(
            self.get_parameter('free_threshold').value
        )
        self._occupied_threshold = float(
            self.get_parameter('occupied_threshold').value
        )
        self._controller_id = str(
            self.get_parameter('controller_id').value
        )
        self._goal_checker_id = str(
            self.get_parameter('goal_checker_id').value
        )
        self._progress_checker_id = str(
            self.get_parameter('progress_checker_id').value
        )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map: OccupancyMap | None = None
        self._pending_goal: PoseStamped | None = None
        self._active_destination: PoseStamped | None = None
        self._active_goal = False
        self._waiting_reason: str | None = None
        self._controller_state_check_pending = False
        self._auto_goal = bool(self.get_parameter('auto_goal').value)
        if self._auto_goal:
            goal = PoseStamped()
            goal.header.frame_id = self._map_frame
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = float(
                self.get_parameter('auto_goal_x').value
            )
            goal.pose.position.y = float(
                self.get_parameter('auto_goal_y').value
            )
            goal.pose.orientation.w = 0.0
            self._pending_goal = goal

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._controller_state_client = self.create_client(
            GetState, '/controller_server/get_state'
        )
        self._action_client = ActionClient(self, FollowPath, 'follow_path')
        self._path_publisher = self.create_publisher(
            Path,
            str(self.get_parameter('path_topic').value),
            path_qos,
        )
        self._map_subscription = self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            self._map_callback,
            map_qos,
        )
        goal_topics = [
            str(self.get_parameter('goal_topic').value),
            str(self.get_parameter('legacy_goal_topic').value),
        ]
        self._goal_subscriptions = [
            self.create_subscription(
                PoseStamped, topic, self._goal_callback, 10
            )
            for topic in dict.fromkeys(goal_topics)
        ]
        self._timer = self.create_timer(0.2, self._process_pending_goal)

        if self._auto_goal:
            self.get_logger().info(
                f'{self._algorithm_name} ready: automatic destination at '
                f'({goal.pose.position.x:.2f}, '
                f'{goal.pose.position.y:.2f}) in {self._map_frame}.'
            )
        else:
            self.get_logger().info(
                f'{self._algorithm_name} ready: set a target in RViz '
                'with the 2D Goal tool '
                f'on {", ".join(dict.fromkeys(goal_topics))}.'
            )

    def _map_callback(self, message: OccupancyGrid) -> None:
        frame_id = message.header.frame_id or self._map_frame
        if frame_id != self._map_frame:
            self._map = None
            self.get_logger().error(
                f'Map frame {frame_id!r} does not match '
                f'{self._map_frame!r}.'
            )
            return
        try:
            self._map = occupancy_grid_to_map(
                message,
                self._free_threshold,
                self._occupied_threshold,
            )
        except ValueError as error:
            self._map = None
            self.get_logger().error(f'Cannot use the current map: {error}')

    def _goal_callback(self, message: PoseStamped) -> None:
        if message.header.frame_id != self._map_frame:
            self.get_logger().error(
                f'Goal frame must be {self._map_frame!r}, got '
                f'{message.header.frame_id!r}.'
            )
            return
        if self._active_goal:
            self.get_logger().warning(
                'A path is already being followed; wait for it to finish '
                'before setting another goal.'
            )
            return
        self._pending_goal = message
        self._waiting_reason = None
        self.get_logger().info(
            f'{self._algorithm_name} goal received at '
            f'({message.pose.position.x:.2f}, '
            f'{message.pose.position.y:.2f}).'
        )

    @abstractmethod
    def _find_path(
        self,
        grid: list[list[int]],
        start: tuple[int, int],
        destination: tuple[int, int],
    ) -> GridSearchResult:
        """Find a route using this navigator's independent algorithm."""

    def _process_pending_goal(self) -> None:
        if self._pending_goal is None or self._active_goal:
            return
        if self._map is None:
            self._log_wait('Waiting for a usable occupancy map.')
            return
        if not self._action_client.server_is_ready():
            self._log_wait('Waiting for Nav2 FollowPath action server.')
            return
        if self._controller_state_check_pending:
            return
        if not self._controller_state_client.service_is_ready():
            self._log_wait('Waiting for Nav2 controller lifecycle state.')
            return

        self._controller_state_check_pending = True
        future = self._controller_state_client.call_async(
            GetState.Request()
        )
        future.add_done_callback(self._controller_state_response)

    def _controller_state_response(self, future) -> None:
        self._controller_state_check_pending = False
        if self._pending_goal is None or self._active_goal:
            return

        error = future.exception()
        if error is not None:
            self._log_wait(
                f'Cannot read Nav2 controller state: {error}'
            )
            return

        response = future.result()
        if response.current_state.id != State.PRIMARY_STATE_ACTIVE:
            self._log_wait('Waiting for Nav2 controller to become active.')
            return

        self._waiting_reason = None
        self._send_pending_goal()

    def _send_pending_goal(self) -> None:
        if self._pending_goal is None or self._active_goal:
            return
        if self._map is None:
            self._log_wait('Waiting for a usable occupancy map.')
            return
        if not self._action_client.server_is_ready():
            self._log_wait('Waiting for Nav2 FollowPath action server.')
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._base_frame,
                Time(),
            )
        except TransformException as error:
            self._log_wait(f'Waiting for robot pose TF: {error}')
            return

        goal = self._pending_goal
        if goal is None:
            return
        self._active_destination = goal
        self._pending_goal = None
        self._waiting_reason = None
        translation = transform.transform.translation
        start_world = (translation.x, translation.y)
        goal_world = (
            goal.pose.position.x,
            goal.pose.position.y,
        )

        try:
            start = self._map.world_to_grid(*start_world)
            destination = self._map.world_to_grid(*goal_world)
        except ValueError as error:
            self.get_logger().error(f'Goal cannot be planned: {error}')
            return

        if self._map.grid[start[1]][start[0]] != 0:
            self.get_logger().error(
                'Current robot cell is occupied or unknown; '
                'path planning cannot start safely.'
            )
            return
        if self._map.grid[destination[1]][destination[0]] != 0:
            self.get_logger().error(
                'Goal cell is occupied or unknown; choose a known free cell.'
            )
            return

        result = self._find_path(self._map.grid, start, destination)
        if not result.path or result.total_cost is None:
            self.get_logger().error(
                f'{self._algorithm_name} found no free route '
                'to the requested goal.'
            )
            return

        path = create_nav_path(
            self._map,
            result.path,
            goal,
            self._map_frame,
            self.get_clock().now().to_msg(),
        )
        nav_goal = FollowPath.Goal()
        nav_goal.path = path
        nav_goal.controller_id = self._controller_id
        nav_goal.goal_checker_id = self._goal_checker_id
        nav_goal.progress_checker_id = self._progress_checker_id

        self._path_publisher.publish(path)
        self._active_goal = True
        self.get_logger().info(
            f'{self._algorithm_name} path: {len(result.path)} cells, '
            f'{result.total_cost * self._map.resolution:.2f} m. '
            'Sending it to Nav2 FollowPath.'
        )
        future = self._action_client.send_goal_async(nav_goal)
        future.add_done_callback(self._goal_response)

    def _log_wait(self, reason: str) -> None:
        if reason != self._waiting_reason:
            self.get_logger().info(reason)
            self._waiting_reason = reason

    def _goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._active_goal = False
            if self._active_destination is not None:
                self._pending_goal = self._active_destination
            self.get_logger().error(
                f'Nav2 rejected the {self._algorithm_name} path.'
            )
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result)

    def _goal_result(self, future) -> None:
        wrapped_result = future.result()
        result = wrapped_result.result
        if (
            wrapped_result.status == GoalStatus.STATUS_SUCCEEDED
            and result.error_code == FollowPath.Result.NONE
        ):
            self.get_logger().info(
                f'{self._algorithm_name} path followed successfully.'
            )
            self._active_destination = None
        else:
            self.get_logger().error(
                f'Nav2 could not follow the {self._algorithm_name} path: '
                f'status={wrapped_result.status}, '
                f'error_code={result.error_code}, '
                f'message={result.error_msg!r}.'
            )
            if self._active_destination is not None:
                self._pending_goal = self._active_destination
                self.get_logger().info(
                    f'Replanning the {self._algorithm_name} route after '
                    'the obstacle or anomaly is cleared.'
                )
        self._active_goal = False
