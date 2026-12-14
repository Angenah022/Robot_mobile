"""Tests for occupancy-grid frontier detection."""

from math import pi

from robot_livreur.autonomy.frontier import (
    cell_center_to_world,
    detect_frontier_clusters,
)


def test_detects_connected_frontier_cells():
    """Free cells bordering unknown space form one frontier cluster."""
    width = 5
    height = 5
    data = [-1] * (width * height)
    for y in (2, 3):
        for x in (2, 3):
            data[y * width + x] = 0

    clusters = detect_frontier_clusters(
        data, width, height, minimum_size=4
    )

    assert len(clusters) == 1
    assert len(clusters[0]) == 4


def test_does_not_treat_occupied_cells_as_frontiers():
    """Occupied and intermediate cells are never frontier candidates."""
    width = 4
    height = 3
    data = [-1] * (width * height)
    data[1 * width + 1] = 0
    data[1 * width + 2] = 100

    clusters = detect_frontier_clusters(
        data, width, height, minimum_size=1
    )

    assert clusters == [[(1, 1)]]


def test_cell_center_conversion_respects_origin_rotation():
    """Grid cells are converted using the rotated map origin."""
    x, y = cell_center_to_world(
        (0, 0),
        height=2,
        resolution=1.0,
        origin=(10.0, 20.0, pi / 2),
    )

    assert abs(x - 9.5) < 1e-9
    assert abs(y - 20.5) < 1e-9
