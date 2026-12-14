"""Test Dijkstra on the collision map generated from the Gazebo delivery world."""

from pathlib import Path

from PIL import Image, ImageDraw

from robot_livreur.planner.map_loader import load_occupancy_map
from robot_livreur.planner.dijkstra import DijkstraPlanner


# ------------------------------------------------
# 1. Chemin de la carte
# ------------------------------------------------

PROJECT_DIR = Path(__file__).resolve().parents[1]

MAP_YAML = PROJECT_DIR / "maps" / "delivery_world.yaml"
MAP_IMAGE = PROJECT_DIR / "maps" / "delivery_world.pgm"
OUTPUT_IMAGE = PROJECT_DIR / "maps" / "delivery_world_dijkstra.png"


# ------------------------------------------------
# 2. Positions réelles du projet
# ------------------------------------------------

START_WORLD = (-4.0, -3.0)

GOAL_WORLD = (4.0, 3.0)


def save_path_overlay(
    path: list[tuple[int, int]],
    start: tuple[int, int],
    goal: tuple[int, int],
) -> None:
    """Save the calculated grid path over the original occupancy map."""
    with Image.open(MAP_IMAGE) as source:
        image = source.convert("RGB")

    draw = ImageDraw.Draw(image)
    points = [(column + 0.5, row + 0.5) for column, row in path]
    draw.line(points, fill=(235, 35, 35), width=3)

    for cell, color in ((start, (30, 190, 60)), (goal, (35, 90, 230))):
        column, row = cell
        center_x = column + 0.5
        center_y = row + 0.5
        radius = 3
        draw.ellipse(
            (
                center_x - radius,
                center_y - radius,
                center_x + radius,
                center_y + radius,
            ),
            fill=color,
            outline=(0, 0, 0),
        )

    image.save(OUTPUT_IMAGE)


def main():

    print("\n========== DIJKSTRA SUR NOTRE CARTE ==========\n")

    # ------------------------------------------------
    # 3. Chargement de la carte
    # ------------------------------------------------

    print("[1] Chargement de la carte...")

    occupancy_map = load_occupancy_map(MAP_YAML)

    print("Carte chargée avec succès.")

    print(f"Dimensions : {occupancy_map.width} x {occupancy_map.height}")

    print(f"Résolution : {occupancy_map.resolution} m/pixel")

    print(f"Origine : {occupancy_map.origin}")

    print(f"Cellules libres : {occupancy_map.free_cells}")

    print(f"Cellules occupées : {occupancy_map.occupied_cells}")

    print(f"Cellules inconnues : {occupancy_map.unknown_cells}")

    # ------------------------------------------------
    # 4. Conversion des positions
    # ------------------------------------------------

    print("\n[2] Conversion des coordonnées...")

    start = occupancy_map.world_to_grid(*START_WORLD)

    goal = occupancy_map.world_to_grid(*GOAL_WORLD)

    print(f"Départ réel : {START_WORLD}")

    print(f"Départ grille : {start}")

    print(f"Destination réelle : {GOAL_WORLD}")

    print(f"Destination grille : {goal}")

    # ------------------------------------------------
    # 5. Vérification des positions
    # ------------------------------------------------

    sx, sy = start
    gx, gy = goal

    if occupancy_map.grid[sy][sx] != 0:
        raise ValueError(
            "Le départ se trouve sur une cellule occupée ou inconnue."
        )

    if occupancy_map.grid[gy][gx] != 0:
        raise ValueError(
            "La destination se trouve sur une cellule occupée ou inconnue."
        )

    # ------------------------------------------------
    # 6. Exécution de Dijkstra
    # ------------------------------------------------

    print("\n[3] Exécution de Dijkstra...")

    planner = DijkstraPlanner(allow_diagonal=True)

    result = planner.find_path(
        occupancy_map.grid,
        start,
        goal
    )

    # ------------------------------------------------
    # 7. Analyse des résultats
    # ------------------------------------------------

    print("\n========== RÉSULTATS ==========\n")

    if not result.path:

        print("Aucun chemin accessible n'a été trouvé.")

        return

    path_length_m = result.total_cost * occupancy_map.resolution

    print("Chemin trouvé avec succès.")

    print(f"Nombre de cellules du chemin : {len(result.path)}")

    print(f"Coût total : {result.total_cost:.4f} cellules")

    print(f"Longueur estimée : {path_length_m:.4f} mètres")

    print(f"Cellules explorées : {result.expanded_nodes}")

    print(f"Temps d'exécution : {result.execution_time_ms:.4f} ms")

    # ------------------------------------------------
    # 8. Conversion du chemin en coordonnées réelles
    # ------------------------------------------------

    world_path = [
        occupancy_map.grid_to_world(x, y)
        for x, y in result.path
    ]

    print("\nPremières positions du chemin en mètres :")

    for index, position in enumerate(world_path[:10]):

        print(f"{index + 1}. X={position[0]:.3f}, Y={position[1]:.3f}")

    if len(world_path) > 10:
        print(f"... et {len(world_path) - 10} autres positions.")

    save_path_overlay(result.path, start, goal)
    print(f"\nCarte avec le chemin : {OUTPUT_IMAGE}")
    print("Légende : chemin rouge, départ vert, destination bleue.")

    print("\n========== FIN DU TEST ==========\n")


if __name__ == "__main__":
    main()