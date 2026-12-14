"""A* grid path planning with Euclidean movement costs."""

from dataclasses import dataclass
from heapq import heappop, heappush
from math import hypot, sqrt
from time import perf_counter
from typing import Sequence


GridPoint = tuple[int, int]


@dataclass(frozen=True)
class AStarResult:
    """Result of an A* grid search."""

    path: list[GridPoint]
    total_cost: float | None
    expanded_nodes: int
    execution_time_ms: float


class AStarPlanner:
    """Find an optimal grid path using A* and an octile heuristic."""

    CARDINAL_MOVES = (
        (0, -1),
        (1, 0),
        (0, 1),
        (-1, 0),
    )
    DIAGONAL_MOVES = (
        (1, -1),
        (1, 1),
        (-1, 1),
        (-1, -1),
    )

    def __init__(self, allow_diagonal: bool = True) -> None:
        self.allow_diagonal = allow_diagonal

    def _heuristic(self, point: GridPoint, goal: GridPoint) -> float:
        dx = abs(goal[0] - point[0])
        dy = abs(goal[1] - point[1])
        if not self.allow_diagonal:
            return float(dx + dy)
        diagonal_steps = min(dx, dy)
        straight_steps = max(dx, dy) - diagonal_steps
        return sqrt(2.0) * diagonal_steps + straight_steps

    def find_path(
        self,
        grid: Sequence[Sequence[int]],
        start: GridPoint,
        goal: GridPoint,
    ) -> AStarResult:
        """Find the least-cost route, returning an empty path if unreachable."""
        start_time = perf_counter()
        if not grid or not grid[0]:
            raise ValueError('La grille est vide.')

        height = len(grid)
        width = len(grid[0])
        if any(len(row) != width for row in grid):
            raise ValueError('La grille doit être rectangulaire.')
        if any(cell not in (0, 1) for row in grid for cell in row):
            raise ValueError(
                'Les cellules doivent contenir uniquement 0 ou 1.'
            )

        sx, sy = start
        gx, gy = goal

        def is_inside(x: int, y: int) -> bool:
            return 0 <= x < width and 0 <= y < height

        if not is_inside(sx, sy):
            raise ValueError('Le départ est hors de la grille.')
        if not is_inside(gx, gy):
            raise ValueError('La destination est hors de la grille.')
        if grid[sy][sx] == 1:
            raise ValueError('Le point de départ est un obstacle.')
        if grid[gy][gx] == 1:
            raise ValueError('La destination est un obstacle.')

        g_scores = {start: 0.0}
        parents: dict[GridPoint, GridPoint] = {}
        open_queue = [(self._heuristic(start, goal), 0.0, start)]
        closed: set[GridPoint] = set()
        expanded_nodes = 0
        moves = self.CARDINAL_MOVES
        if self.allow_diagonal:
            moves += self.DIAGONAL_MOVES

        while open_queue:
            _, current_cost, current = heappop(open_queue)
            if current in closed:
                continue
            if current_cost > g_scores.get(current, float('inf')):
                continue

            closed.add(current)
            expanded_nodes += 1
            if current == goal:
                break

            x, y = current
            for dx, dy in moves:
                nx = x + dx
                ny = y + dy
                if not is_inside(nx, ny) or grid[ny][nx] == 1:
                    continue
                if dx != 0 and dy != 0 and (
                    grid[y][nx] == 1 or grid[ny][x] == 1
                ):
                    continue

                neighbor = (nx, ny)
                if neighbor in closed:
                    continue
                candidate_cost = current_cost + hypot(dx, dy)
                if candidate_cost >= g_scores.get(
                    neighbor, float('inf')
                ):
                    continue

                g_scores[neighbor] = candidate_cost
                parents[neighbor] = current
                priority = candidate_cost + self._heuristic(
                    neighbor, goal
                )
                heappush(
                    open_queue,
                    (priority, candidate_cost, neighbor),
                )

        execution_time_ms = (perf_counter() - start_time) * 1000.0
        if goal not in g_scores:
            return AStarResult(
                path=[],
                total_cost=None,
                expanded_nodes=expanded_nodes,
                execution_time_ms=execution_time_ms,
            )

        path = [goal]
        current = goal
        while current != start:
            current = parents[current]
            path.append(current)
        path.reverse()

        return AStarResult(
            path=path,
            total_cost=g_scores[goal],
            expanded_nodes=expanded_nodes,
            execution_time_ms=execution_time_ms,
        )
