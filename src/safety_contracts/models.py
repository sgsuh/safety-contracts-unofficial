"""Vehicle and traffic models, continuously differentiable for gradient-based optimization.

Vehicle states are (x, y, heading, speed) and inputs are (steering angle, acceleration).
All functions accept numeric or CasADi symbolic arguments. See docs/formulation.md, section 2.
"""

import casadi as ca

from safety_contracts.parameters import DriverParams, Scenario, VehicleParams

NX = 4
NU = 2

# Smoothing constants (ours, not from the paper).
GAP_FLOOR = 0.5  # m, keeps the IDM finite when vehicles touch
MAX_BRAKING = 9.0  # m/s^2, roughly the friction limit
AHEAD_SCALE = 0.5  # m
LATERAL_SCALE = 0.1  # m
RANGE_SCALE = 1.0  # m


def smooth_max(value, floor, width):
    """Smooth upper bound of max(value, floor), exceeding it by at most width / 2."""
    excess = value - floor
    return floor + (excess + ca.sqrt(excess**2 + width**2)) / 2


def _sigmoid(value):
    return (1 + ca.tanh(value / 2)) / 2


def bicycle(state, control, vehicle: VehicleParams):
    """Kinematic bicycle model."""
    heading, speed = state[2], state[3]
    return ca.vertcat(
        speed * ca.cos(heading),
        speed * ca.sin(heading),
        speed / vehicle.wheelbase * ca.tan(control[0]),
        control[1],
    )


def leader_weight(state, other, driver: DriverParams, vehicle: VehicleParams):
    """Weight in (0, 1): close to 1 if `other` is ahead, laterally overlapping and in range."""
    dx = other[0] - state[0]
    dy = ca.sqrt((other[1] - state[1]) ** 2 + 1e-4)
    return (
        _sigmoid(dx / AHEAD_SCALE)
        * _sigmoid((vehicle.width - dy) / LATERAL_SCALE)
        * _sigmoid((driver.perception_range - dx) / RANGE_SCALE)
    )


def idm_acceleration(state, others, driver: DriverParams, vehicle: VehicleParams):
    """Intelligent Driver Model along a straight road.

    Interaction terms are summed over all vehicles ahead. The closest one dominates, and the sum
    avoids a discontinuous choice of the leader.
    """
    speed = state[3]
    interaction = 0
    for other in others:
        gap = smooth_max(other[0] - state[0] - vehicle.length, GAP_FLOOR, 0.1)
        closing_speed = speed - other[3]
        dynamic_gap = speed * driver.time_headway + speed * closing_speed / (
            2 * ca.sqrt(driver.max_accel * driver.comfort_decel)
        )
        desired_gap = driver.min_gap + smooth_max(dynamic_gap, 0, 0.1)
        interaction += leader_weight(state, other, driver, vehicle) * (desired_gap / gap) ** 2
    free_road = 1 - (speed / driver.v_ref) ** driver.speed_exponent
    return smooth_max(driver.max_accel * (free_road - interaction), -MAX_BRAKING, 0.2)


def pure_pursuit_steering(state, target_y, driver: DriverParams, vehicle: VehicleParams):
    """Steering towards the line y = target_y."""
    angle = ca.atan2(target_y - state[1], driver.lookahead) - state[2]
    return ca.atan(2 * vehicle.wheelbase * ca.sin(angle) / driver.lookahead)


def traffic_controls(joint_state, scenario: Scenario):
    """Undisturbed inputs of all traffic vehicles, stacked as (steer, accel) per vehicle."""
    vehicles = ca.vertsplit(joint_state, NX)
    controls = []
    for i in range(1, scenario.n_traffic + 1):
        others = vehicles[:i] + vehicles[i + 1 :]
        controls += [
            pure_pursuit_steering(
                vehicles[i], scenario.road.right_lane_center, scenario.driver, scenario.vehicle
            ),
            idm_acceleration(vehicles[i], others, scenario.driver, scenario.vehicle),
        ]
    return ca.vertcat(*controls)


def joint_dynamics(scenario: Scenario) -> ca.Function:
    """Build f(x, u, w) for the ego vehicle followed by all traffic vehicles.

    `u` is the ego input. `w` is added to the steering and acceleration of the traffic vehicles.
    """
    n = scenario.n_traffic
    x = ca.SX.sym("x", NX * (n + 1))
    u = ca.SX.sym("u", NU)
    w = ca.SX.sym("w", NU * n)
    controls = ca.vertsplit(ca.vertcat(u, traffic_controls(x, scenario) + w), NU)
    states = ca.vertsplit(x, NX)
    derivatives = [bicycle(s, c, scenario.vehicle) for s, c in zip(states, controls, strict=True)]
    return ca.Function("f", [x, u, w], [ca.vertcat(*derivatives)], ["x", "u", "w"], ["dx"])
