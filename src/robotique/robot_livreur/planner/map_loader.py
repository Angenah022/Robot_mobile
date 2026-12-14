"""
Chargement et conversion d'une carte ROS 2.

Fichiers utilisés :
    - delivery_map.yaml
    - delivery_map.pgm

Convention de la grille :
    0 : cellule libre
    1 : cellule occupée ou inconnue

Les coordonnées de grille sont représentées par (x, y).
La grille est indexée sous la forme grid[y][x].
"""

from dataclasses import dataclass
from pathlib import Path
from math import cos, sin, floor

import yaml
from PIL import Image


@dataclass
class OccupancyMap:
    """Représentation exploitable d'une carte d'occupation."""

    grid: list[list[int]]
    resolution: float
    origin: tuple[float, float, float]

    free_cells: int
    occupied_cells: int
    unknown_cells: int

    @property
    def width(self) -> int:
        return len(self.grid[0])

    @property
    def height(self) -> int:
        return len(self.grid)

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """
        Convertit une position du monde réel en coordonnées de grille.

        Coordonnées réelles : mètres
        Coordonnées de grille : pixels
        """

        origin_x, origin_y, yaw = self.origin

        dx = x - origin_x
        dy = y - origin_y

        # Rotation inverse de l'origine de la carte
        local_x = cos(yaw) * dx + sin(yaw) * dy
        local_y = -sin(yaw) * dx + cos(yaw) * dy

        column = floor(local_x / self.resolution)
        row_from_bottom = floor(local_y / self.resolution)

        # L'image PGM commence en haut, contrairement
        # au repère cartésien du monde.
        row = self.height - 1 - row_from_bottom

        if not (0 <= column < self.width):
            raise ValueError(
                f"La position X={x} est hors de la carte."
            )

        if not (0 <= row < self.height):
            raise ValueError(
                f"La position Y={y} est hors de la carte."
            )

        return column, row

    def grid_to_world(self, column: int, row: int) -> tuple[float, float]:
        """
        Convertit le centre d'une cellule en coordonnées du monde réel.
        """

        if not (0 <= column < self.width):
            raise ValueError("Colonne hors de la carte.")

        if not (0 <= row < self.height):
            raise ValueError("Ligne hors de la carte.")

        origin_x, origin_y, yaw = self.origin

        local_x = (column + 0.5) * self.resolution
        local_y = (self.height - row - 0.5) * self.resolution

        world_x = (
            origin_x
            + cos(yaw) * local_x
            - sin(yaw) * local_y
        )

        world_y = (
            origin_y
            + sin(yaw) * local_x
            + cos(yaw) * local_y
        )

        return world_x, world_y


def load_occupancy_map(
    yaml_path: str | Path,
    unknown_as_obstacle: bool = True
) -> OccupancyMap:
    """
    Charge une carte ROS 2 à partir de son fichier YAML.

    Les cellules inconnues sont considérées comme des obstacles
    par défaut pour privilégier une planification prudente.
    """

    yaml_path = Path(yaml_path).expanduser().resolve()

    if not yaml_path.is_file():
        raise FileNotFoundError(
            f"Fichier YAML introuvable : {yaml_path}"
        )

    # ------------------------------------------------
    # 1. Lecture du fichier YAML
    # ------------------------------------------------

    with yaml_path.open("r", encoding="utf-8") as file:
        metadata = yaml.safe_load(file)

    image_name = metadata.get("image")

    if not image_name:
        raise ValueError("Le YAML ne contient pas de champ 'image'.")

    image_path = (yaml_path.parent / image_name).resolve()

    if not image_path.is_file():
        raise FileNotFoundError(
            f"Image de carte introuvable : {image_path}"
        )

    # ------------------------------------------------
    # 2. Lecture des paramètres de la carte
    # ------------------------------------------------

    resolution = float(metadata["resolution"])

    if resolution <= 0:
        raise ValueError("La résolution doit être positive.")

    origin = tuple(float(v) for v in metadata["origin"])

    if len(origin) != 3:
        raise ValueError("L'origine doit contenir trois valeurs.")

    negate = int(metadata.get("negate", 0))

    if negate not in (0, 1):
        raise ValueError("Le paramètre negate doit être égal à 0 ou 1.")

    occupied_thresh = float(metadata["occupied_thresh"])
    free_thresh = float(metadata["free_thresh"])

    if not (0 <= free_thresh < occupied_thresh <= 1):
        raise ValueError("Les seuils d'occupation sont invalides.")

    mode = metadata.get("mode", "trinary")

    if mode != "trinary":
        raise NotImplementedError(
            f"Le mode '{mode}' n'est pas encore pris en charge. "
            "Cette première version utilise le mode trinary."
        )

    # ------------------------------------------------
    # 3. Chargement de l'image PGM
    # ------------------------------------------------

    with Image.open(image_path) as image:
        image = image.convert("L")

        width, height = image.size
        pixels = list(image.getdata())

    # ------------------------------------------------
    # 4. Conversion des pixels en cellules
    # ------------------------------------------------

    grid = []

    free_cells = 0
    occupied_cells = 0
    unknown_cells = 0

    for row_index in range(height):

        row = []

        for column_index in range(width):

            pixel = pixels[row_index * width + column_index]

            # Probabilité d'occupation
            pixel_value = pixel / 255.0

            if negate == 0:
                occupancy = 1.0 - pixel_value
            else:
                occupancy = pixel_value

            # Classification
            if occupancy > occupied_thresh:

                cell = 1
                occupied_cells += 1

            elif occupancy < free_thresh:

                cell = 0
                free_cells += 1

            else:

                unknown_cells += 1
                cell = 1 if unknown_as_obstacle else 0

            row.append(cell)

        grid.append(row)

    # ------------------------------------------------
    # 5. Construction de l'objet carte
    # ------------------------------------------------

    return OccupancyMap(
        grid=grid,
        resolution=resolution,
        origin=origin,
        free_cells=free_cells,
        occupied_cells=occupied_cells,
        unknown_cells=unknown_cells,
    )