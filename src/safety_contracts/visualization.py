"""Plots in the style of Figs. 1 and 3 of the paper."""

import numpy as np
from matplotlib.axes import Axes
from matplotlib.patches import Polygon, Rectangle

from safety_contracts.geometry import footprint_corners
from safety_contracts.parameters import Box, Scenario

EGO_COLOR = "#1f6fc4"
TRAFFIC_COLOR = "#8b1a1a"
INITIAL_COLOR = "#4c9f50"
GOAL_COLOR = "#f0605a"
CONTRACT_COLOR = "#7db4ea"


def _add_box(ax: Axes, box: Box, color, label):
    (x0, y0), (x1, y1) = box.lower[:2], box.upper[:2]
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=color, alpha=0.7, label=label))


def draw_road(ax: Axes, scenario: Scenario, x_max=None):
    """Draw the road with the initial and goal sets of the ego vehicle."""
    road = scenario.road
    x_max = road.length if x_max is None else x_max
    ax.add_patch(Rectangle((0, -road.lane_width), x_max, 2 * road.lane_width, color="0.82"))
    ax.axhline(0, color="white", lw=2)
    _add_box(ax, scenario.ego_initial, INITIAL_COLOR, "initial set")
    _add_box(ax, scenario.ego_goal, GOAL_COLOR, "goal set")
    ax.set(
        xlim=(0, x_max),
        ylim=(-road.lane_width - 0.5, road.lane_width + 0.5),
        aspect="equal",
        xlabel="x [m]",
        ylabel="y [m]",
    )


def draw_trajectories(ax: Axes, states, alpha=1.0, lw=1.5):
    """Draw the center paths of one rollout, states of shape (T + 1, vehicles, 4)."""
    for i, path in enumerate(np.swapaxes(states, 0, 1)):
        color = EGO_COLOR if i == 0 else TRAFFIC_COLOR
        ax.plot(path[:, 0], path[:, 1], color=color, alpha=alpha, lw=lw)


def draw_vehicles(ax: Axes, states, scenario: Scenario):
    """Draw the footprints at one time step, states of shape (vehicles, 4)."""
    for i, corners in enumerate(footprint_corners(states, scenario.vehicle)):
        color = EGO_COLOR if i == 0 else TRAFFIC_COLOR
        ax.add_patch(Polygon(corners, facecolor=color, edgecolor="black", lw=0.8, zorder=3))


def draw_contract(ax: Axes, polygon, label="contract"):
    """Draw the allowed region of the ego center, a shapely polygon. Empty sets are skipped."""
    if polygon.is_empty:
        return
    ax.add_patch(
        Polygon(
            np.asarray(polygon.exterior.coords),
            facecolor=CONTRACT_COLOR,
            edgecolor=EGO_COLOR,
            alpha=0.7,
            zorder=2,
            label=label,
        )
    )
