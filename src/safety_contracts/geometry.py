"""Planar geometry of vehicle footprints and half-space contracts."""

import numpy as np
import shapely

from safety_contracts.parameters import VehicleParams


def footprint_corners(states, vehicle: VehicleParams) -> np.ndarray:
    """Corners of the vehicle rectangles, shape (..., 4, 2), for states of shape (..., 4)."""
    states = np.asarray(states, dtype=float)
    local = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * [vehicle.length / 2, vehicle.width / 2]
    cos, sin = np.cos(states[..., 2, None]), np.sin(states[..., 2, None])
    x = states[..., 0, None] + cos * local[:, 0] - sin * local[:, 1]
    y = states[..., 1, None] + sin * local[:, 0] + cos * local[:, 1]
    return np.stack([x, y], axis=-1)


def footprints_overlap(states_a, states_b, vehicle: VehicleParams) -> np.ndarray:
    """Exact rectangle overlap test, broadcast over all leading dimensions."""
    a, b = np.broadcast_arrays(np.asarray(states_a, dtype=float), np.asarray(states_b, dtype=float))
    # Vehicles further apart than their diagonal cannot overlap, which avoids most exact tests.
    distance = np.hypot(a[..., 0] - b[..., 0], a[..., 1] - b[..., 1])
    near = distance <= np.hypot(vehicle.length, vehicle.width) + 1e-6
    overlap = np.zeros(near.shape, dtype=bool)
    overlap[near] = shapely.intersects(
        shapely.polygons(footprint_corners(a[near], vehicle)),
        shapely.polygons(footprint_corners(b[near], vehicle)),
    )
    return overlap[()]


def halfspaces_to_polygon(normals, offsets, bounds) -> shapely.Polygon:
    """Polygon {p : normals @ p <= offsets} within bounds (x_min, y_min, x_max, y_max)."""
    polygon = shapely.box(*bounds)
    center = np.array([bounds[0] + bounds[2], bounds[1] + bounds[3]]) / 2
    for normal, offset in zip(np.atleast_2d(normals), np.atleast_1d(offsets), strict=True):
        length = np.linalg.norm(normal)
        normal, offset = normal / length, offset / length
        tangent = np.array([-normal[1], normal[0]])
        foot = center + (offset - normal @ center) * normal
        # A rectangle on the feasible side, large enough to cover the bounds.
        reach = np.hypot(bounds[2] - bounds[0], bounds[3] - bounds[1]) + np.linalg.norm(
            foot - center
        )
        corners = [
            foot + reach * tangent,
            foot - reach * tangent,
            foot - reach * tangent - 2 * reach * normal,
            foot + reach * tangent - 2 * reach * normal,
        ]
        polygon = polygon.intersection(shapely.Polygon(corners))
    return polygon
