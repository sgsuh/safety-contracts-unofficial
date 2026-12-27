"""Independent geometry checks shared by the tests."""

import numpy as np
from shapely import Polygon

from safety_contracts.parameters import VehicleParams

VEHICLE = VehicleParams()
HALF_LENGTH = VEHICLE.length / 2
HALF_WIDTH = VEHICLE.width / 2


def rotation(theta):
    return np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])


def footprint(z, theta):
    corners = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * [HALF_LENGTH, HALF_WIDTH]
    return Polygon(corners @ rotation(theta).T + z)
