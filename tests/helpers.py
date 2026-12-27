"""Independent geometry checks shared by the tests."""

import numpy as np
from shapely import Polygon

HALF_LENGTH = 2.25
HALF_WIDTH = 0.9


def rotation(theta):
    return np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])


def footprint(z, theta):
    corners = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * [HALF_LENGTH, HALF_WIDTH]
    return Polygon(corners @ rotation(theta).T + z)
