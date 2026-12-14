"""Generate a conservative 2D map from the Gazebo delivery world geometry."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image


PROJECT_DIR = Path(__file__).resolve().parents[1]
WORLD_FILE = PROJECT_DIR / 'worlds' / 'delivery_world.sdf'
MAP_DIRECTORY = PROJECT_DIR / 'maps'
MAP_NAME = 'delivery_world'
RESOLUTION = 0.05
OBSTACLE_CLEARANCE = 0.28
BOUNDARY_CLEARANCE = 0.30


def _read_pose(element: ET.Element | None) -> tuple[float, ...]:
    if element is None or not element.text:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    values = tuple(float(value) for value in element.text.split())
    if len(values) != 6:
        raise ValueError('SDF poses must contain six values.')
    return values


def _rotate(x: float, y: float, yaw: float) -> tuple[float, float]:
    return (
        math.cos(yaw) * x - math.sin(yaw) * y,
        math.sin(yaw) * x + math.cos(yaw) * y,
    )


def _world_geometry(
) -> tuple[tuple[float, float, float, float], list[tuple[float, ...]]]:
    root = ET.parse(WORLD_FILE).getroot()
    world = root.find('./world')
    if world is None:
        raise ValueError(f'No world element in {WORLD_FILE}.')

    models = world.findall('./model')
    ground = next(
        (model for model in models if model.get('name') == 'ground'),
        None,
    )
    if ground is None:
        raise ValueError('The delivery world must define a ground model.')

    ground_pose = _read_pose(ground.find('./pose'))
    plane_size = ground.find(
        './link/collision/geometry/plane/size'
    )
    if plane_size is None or not plane_size.text:
        raise ValueError('The ground model must define a sized plane.')
    ground_width, ground_height = (
        float(value) for value in plane_size.text.split()
    )
    if abs(ground_pose[5]) > 1e-9:
        raise ValueError('Rotated ground planes are not supported.')
    bounds = (
        ground_pose[0] - ground_width / 2.0,
        ground_pose[1] - ground_height / 2.0,
        ground_pose[0] + ground_width / 2.0,
        ground_pose[1] + ground_height / 2.0,
    )

    boxes = []
    for model in models:
        if model is ground:
            continue
        model_pose = _read_pose(model.find('./pose'))
        for link in model.findall('./link'):
            link_pose = _read_pose(link.find('./pose'))
            for collision in link.findall('./collision'):
                size = collision.find('./geometry/box/size')
                if size is None or not size.text:
                    raise ValueError(
                        'Unsupported collision in model '
                        f'{model.get("name")!r}; expected a box.'
                    )
                size_x, size_y, _ = (
                    float(value) for value in size.text.split()
                )
                collision_pose = _read_pose(collision.find('./pose'))

                link_x, link_y = _rotate(
                    link_pose[0],
                    link_pose[1],
                    model_pose[5],
                )
                collision_x, collision_y = _rotate(
                    collision_pose[0],
                    collision_pose[1],
                    model_pose[5] + link_pose[5],
                )
                center_x = model_pose[0] + link_x + collision_x
                center_y = model_pose[1] + link_y + collision_y
                yaw = model_pose[5] + link_pose[5] + collision_pose[5]
                half_x = (
                    abs(math.cos(yaw)) * size_x / 2.0
                    + abs(math.sin(yaw)) * size_y / 2.0
                    + OBSTACLE_CLEARANCE
                )
                half_y = (
                    abs(math.sin(yaw)) * size_x / 2.0
                    + abs(math.cos(yaw)) * size_y / 2.0
                    + OBSTACLE_CLEARANCE
                )
                boxes.append(
                    (
                        center_x - half_x,
                        center_y - half_y,
                        center_x + half_x,
                        center_y + half_y,
                    )
                )
    return bounds, boxes


def generate_map() -> tuple[Path, Path]:
    bounds, boxes = _world_geometry()
    min_x, min_y, max_x, max_y = bounds
    width = round((max_x - min_x) / RESOLUTION)
    height = round((max_y - min_y) / RESOLUTION)
    if not math.isclose(width * RESOLUTION, max_x - min_x):
        raise ValueError('Ground width must be a multiple of the resolution.')
    if not math.isclose(height * RESOLUTION, max_y - min_y):
        raise ValueError('Ground height must be a multiple of the resolution.')

    pixels = bytearray([254]) * (width * height)
    occupied_cells = 0
    for row in range(height):
        world_y = min_y + (height - row - 0.5) * RESOLUTION
        for column in range(width):
            world_x = min_x + (column + 0.5) * RESOLUTION
            occupied = (
                world_x < min_x + BOUNDARY_CLEARANCE
                or world_x > max_x - BOUNDARY_CLEARANCE
                or world_y < min_y + BOUNDARY_CLEARANCE
                or world_y > max_y - BOUNDARY_CLEARANCE
                or any(
                    box_min_x <= world_x <= box_max_x
                    and box_min_y <= world_y <= box_max_y
                    for box_min_x, box_min_y, box_max_x, box_max_y in boxes
                )
            )
            if occupied:
                pixels[row * width + column] = 0
                occupied_cells += 1

    MAP_DIRECTORY.mkdir(parents=True, exist_ok=True)
    image_path = MAP_DIRECTORY / f'{MAP_NAME}.pgm'
    yaml_path = MAP_DIRECTORY / f'{MAP_NAME}.yaml'
    Image.frombytes('L', (width, height), bytes(pixels)).save(image_path)
    yaml_path.write_text(
        f'image: {image_path.name}\n'
        'mode: trinary\n'
        f'resolution: {RESOLUTION:.3f}\n'
        f'origin: [{min_x:.3f}, {min_y:.3f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n',
        encoding='utf-8',
    )
    print(
        f'Generated {yaml_path} ({width}x{height}, '
        f'{occupied_cells} occupied cells).'
    )
    return yaml_path, image_path


if __name__ == '__main__':
    generate_map()
