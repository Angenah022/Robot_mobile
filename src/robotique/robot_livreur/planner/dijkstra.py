"""
Algorithme de Dijkstra pour la planification
de chemin d'un robot mobile.

Convention de la grille :
    0 : cellule libre
    1 : cellule occupée

Les coordonnées sont représentées par (x, y).
La grille est indexée sous la forme grid[y][x].
"""

from dataclasses import dataclass
from heapq import heappop, heappush
from math import hypot
from time import perf_counter

from typing import Sequence


GridPoint = tuple[int, int]


@dataclass(frozen=True)
class DijkstraResult:
    """Résultat de la recherche de chemin."""

    path: list[GridPoint]
    total_cost: float | None
    expanded_nodes: int
    execution_time_ms: float


class DijkstraPlanner:
    """Planificateur utilisant l'algorithme de Dijkstra."""

    # Déplacements horizontaux et verticaux
    CARDINAL_MOVES = (
        (0, -1),
        (1, 0),
        (0, 1),
        (-1, 0),
    )

    # Déplacements diagonaux
    DIAGONAL_MOVES = (
        (1, -1),
        (1, 1),
        (-1, 1),
        (-1, -1),
    )

    def __init__(self, allow_diagonal: bool = True):
        self.allow_diagonal = allow_diagonal

    def find_path(
        self,
        grid: Sequence[Sequence[int]],
        start: GridPoint,
        goal: GridPoint,
    ) -> DijkstraResult:

        start_time = perf_counter()

        # ------------------------------------------------
        # 1. Vérification de la grille
        # ------------------------------------------------

        if not grid or not grid[0]:
            raise ValueError("La grille est vide.")

        height = len(grid)
        width = len(grid[0])

        if any(len(row) != width for row in grid):
            raise ValueError("La grille doit être rectangulaire.")

        if any(
            cell not in (0, 1)
            for row in grid
            for cell in row
        ):
            raise ValueError(
                "Les cellules doivent contenir uniquement 0 ou 1."
            )

        # ------------------------------------------------
        # 2. Vérification des positions
        # ------------------------------------------------

        sx, sy = start
        gx, gy = goal

        def is_inside(x: int, y: int) -> bool:
            return 0 <= x < width and 0 <= y < height

        if not is_inside(sx, sy):
            raise ValueError("Le départ est hors de la grille.")

        if not is_inside(gx, gy):
            raise ValueError("La destination est hors de la grille.")

        if grid[sy][sx] == 1:
            raise ValueError("Le point de départ est un obstacle.")

        if grid[gy][gx] == 1:
            raise ValueError("La destination est un obstacle.")

        # ------------------------------------------------
        # 3. Initialisation
        # ------------------------------------------------

        distances = {
            start: 0.0
        }

        parents = {}

        priority_queue = [
            (0.0, start)
        ]

        visited = set()

        expanded_nodes = 0

        moves = self.CARDINAL_MOVES

        if self.allow_diagonal:
            moves += self.DIAGONAL_MOVES

        # ------------------------------------------------
        # 4. Exploration de la grille
        # ------------------------------------------------

        while priority_queue:

            current_cost, current = heappop(priority_queue)

            if current in visited:
                continue

            visited.add(current)

            expanded_nodes += 1

            if current == goal:
                break

            x, y = current

            # Explorer les cellules voisines
            for dx, dy in moves:

                nx = x + dx
                ny = y + dy

                # Vérifier les limites
                if not is_inside(nx, ny):
                    continue

                # Ignorer les obstacles
                if grid[ny][nx] == 1:
                    continue

                # Éviter de couper les coins des obstacles
                if dx != 0 and dy != 0:

                    if (
                        grid[y][nx] == 1
                        or grid[ny][x] == 1
                    ):
                        continue

                neighbor = (nx, ny)

                if neighbor in visited:
                    continue

                # Coût du déplacement
                move_cost = hypot(dx, dy)

                new_cost = current_cost + move_cost

                # Mettre à jour si le chemin est meilleur
                if new_cost < distances.get(
                    neighbor,
                    float("inf")
                ):

                    distances[neighbor] = new_cost

                    parents[neighbor] = current

                    heappush(
                        priority_queue,
                        (new_cost, neighbor)
                    )

        # ------------------------------------------------
        # 5. Vérification du résultat
        # ------------------------------------------------

        execution_time = (
            perf_counter() - start_time
        ) * 1000

        if goal not in distances:

            return DijkstraResult(
                path=[],
                total_cost=None,
                expanded_nodes=expanded_nodes,
                execution_time_ms=execution_time,
            )

        # ------------------------------------------------
        # 6. Reconstruction du chemin
        # ------------------------------------------------

        path = [goal]

        current = goal

        while current != start:

            current = parents[current]

            path.append(current)

        path.reverse()

        # ------------------------------------------------
        # 7. Retour des résultats
        # ------------------------------------------------

        return DijkstraResult(
            path=path,
            total_cost=distances[goal],
            expanded_nodes=expanded_nodes,
            execution_time_ms=execution_time,
        )