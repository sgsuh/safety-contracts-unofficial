"""Vehicle, driver, road and scenario parameters.

Sources and open questions for every value are listed in docs/formulation.md, section 8.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class VehicleParams:
    length: float = 4.5
    width: float = 1.8
    wheelbase: float = 2.7


@dataclass(frozen=True)
class DriverParams:
    """Behavior of a traffic vehicle (Table 2 of the paper)."""

    v_ref: float
    max_accel: float
    comfort_decel: float
    min_gap: float
    time_headway: float
    lookahead: float
    steer_variance: float
    accel_variance: float
    speed_exponent: float = 4.0
    perception_range: float = 100.0

    @property
    def disturbance_variance(self) -> np.ndarray:
        return np.array([self.steer_variance, self.accel_variance])


NORMAL = DriverParams(
    v_ref=10.0,
    max_accel=1.0,
    comfort_decel=3.0,
    min_gap=1.0,
    time_headway=0.1,
    lookahead=15.0,
    steer_variance=0.1,
    accel_variance=0.1,
)

# The paper prints v_ref = 1.5 m/s, which is not usable at highway speed.
AGGRESSIVE = DriverParams(
    v_ref=15.0,
    max_accel=4.0,
    comfort_decel=6.0,
    min_gap=0.5,
    time_headway=0.05,
    lookahead=10.0,
    steer_variance=5.0,
    accel_variance=2.5,
)


@dataclass(frozen=True)
class Road:
    """Straight two-lane road with the centerline at y = 0 and the right lane at y < 0."""

    length: float = 80.0
    lane_width: float = 3.5

    @property
    def right_lane_center(self) -> float:
        return -self.lane_width / 2

    @property
    def left_lane_center(self) -> float:
        return self.lane_width / 2


@dataclass(frozen=True)
class Box:
    """Axis-aligned set of vehicle states (x, y, heading, speed)."""

    lower: tuple[float, float, float, float]
    upper: tuple[float, float, float, float]

    @property
    def center(self) -> np.ndarray:
        return (np.array(self.lower) + np.array(self.upper)) / 2


@dataclass(frozen=True)
class Scenario:
    """Ego vehicle between a trailing and a leading car in the right lane (section 4.1)."""

    driver: DriverParams = NORMAL
    vehicle: VehicleParams = field(default_factory=VehicleParams)
    road: Road = field(default_factory=Road)
    ego_initial: Box = Box((22.5, -2.3, 0.0, 9.0), (28.5, -1.3, 0.0, 11.0))
    ego_goal: Box = Box((72.5, -2.3, -0.5, 0.0), (76.5, -1.5, 0.5, 20.0))
    traffic_initial: tuple[tuple[float, float, float, float], ...] = (
        (6.5, -1.5, 0.0, 10.0),
        (43.0, -1.5, 0.0, 10.0),
    )
    steps: int = 60
    dt: float = 0.08
    traffic_steer_limit: float = 0.6
    ego_input_lower: tuple[float, float] = (-0.15, -6.0)
    ego_input_upper: tuple[float, float] = (0.15, 3.0)
    heading_limit: float = 0.5
    speed_limit: float = 20.0
    road_edge_margin: float = 0.1

    @property
    def n_traffic(self) -> int:
        return len(self.traffic_initial)

    @property
    def max_lateral_position(self) -> float:
        """Largest |y| of a vehicle center that keeps an aligned vehicle on the road."""
        return self.road.lane_width - self.vehicle.width / 2 - self.road_edge_margin

    @property
    def nominal_initial_state(self) -> np.ndarray:
        """Joint state (ego, traffic...) with the ego at the center of its initial set."""
        return np.concatenate([self.ego_initial.center, *map(np.array, self.traffic_initial)])
