"""Pure helpers for detecting frontiers in an occupancy grid."""

from collections import deque
from math import cos, sin
from typing import Sequence


GridCell = tuple[int, int]


def detect_frontier_clusters(
    data: Sequence[int],
    width: int,
    height: int,
    minimum_size: int = 8,
    free_threshold: int = 25,
) -> list[list[GridCell]]:
    """Return connected free-cell clusters adjacent to unknown space."""
    if width <= 0 or height <= 0:
        raise ValueError('Grid dimensions must be positive.')
    if len(data) != width * height:
        raise ValueError(
            'Occupancy data length does not match grid dimensions.'
        )
    if minimum_size < 1:
        raise ValueError('Minimum cluster size must be positive.')

    frontier_mask = bytearray(width * height)
    neighbors = (
        (-1, -1), (0, -1), (1, -1),
        (-1, 0),            (1, 0),
        (-1, 1),  (0, 1),   (1, 1),
    )

    for y in range(height):
        for x in range(width):
            index = y * width + x
            value = data[index]
            if value < 0 or value > free_threshold:
                continue

            for dx, dy in neighbors:
                nx = x + dx
                ny = y + dy
                if 0 <= nx < width and 0 <= ny < height:
                    if data[ny * width + nx] == -1:
                        frontier_mask[index] = 1
                        break

    visited = bytearray(width * height)
    clusters: list[list[GridCell]] = []

    for start_index, is_frontier in enumerate(frontier_mask):
        if not is_frontier or visited[start_index]:
            continue

        queue = deque([start_index])
        visited[start_index] = 1
        cluster: list[GridCell] = []

        while queue:
            index = queue.popleft()
            x = index % width
            y = index // width
            cluster.append((x, y))

            for dx, dy in neighbors:
                nx = x + dx
                ny = y + dy
                if not (0 <= nx < width and 0 <= ny < height):
                    continue

                neighbor_index = ny * width + nx
                if (
                    frontier_mask[neighbor_index]
                    and not visited[neighbor_index]
                ):
                    visited[neighbor_index] = 1
                    queue.append(neighbor_index)

        if len(cluster) >= minimum_size:
            clusters.append(cluster)

    return clusters


def cell_center_to_world(
    cell: GridCell,
    height: int,
    resolution: float,
    origin: tuple[float, float, float],
) -> tuple[float, float]:
    """Convert an occupancy-grid cell to its world-coordinate center."""
    column, row = cell
    origin_x, origin_y, yaw = origin
    local_x = (column + 0.5) * resolution
    local_y = (row + 0.5) * resolution

    world_x = origin_x + cos(yaw) * local_x - sin(yaw) * local_y
    world_y = origin_y + sin(yaw) * local_x + cos(yaw) * local_y
    return world_x, world_y
