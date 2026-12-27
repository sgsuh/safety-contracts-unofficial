import casadi as ca
import numpy as np
import pytest

from helpers import footprint
from safety_contracts.models import (
    MAX_BRAKING,
    bicycle,
    idm_acceleration,
    joint_dynamics,
    pure_pursuit_steering,
    smooth_max,
)
from safety_contracts.parameters import AGGRESSIVE, NORMAL, Road, Scenario, VehicleParams

VEHICLE = VehicleParams()
LANE = Road().right_lane_center
DRIVERS = pytest.mark.parametrize("driver", [NORMAL, AGGRESSIVE], ids=["normal", "aggressive"])


def car(x=0.0, y=LANE, heading=0.0, speed=10.0):
    return np.array([x, y, heading, speed])


def idm(state, others, driver):
    return float(idm_acceleration(state, others, driver, VEHICLE))


def rk4(f, x, dt, steps):
    trajectory = [np.asarray(x, dtype=float)]
    for _ in range(steps):
        x = trajectory[-1]
        k1 = f(x)
        k2 = f(x + dt / 2 * k1)
        k3 = f(x + dt / 2 * k2)
        k4 = f(x + dt * k3)
        trajectory.append(x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
    return np.array(trajectory)


def test_smooth_max_bounds():
    values = np.linspace(-5, 5, 101)
    excess = np.array([float(smooth_max(v, 1.0, 0.1)) for v in values]) - np.maximum(values, 1.0)
    assert np.all(excess >= 0) and np.all(excess <= 0.05 + 1e-12)


def test_bicycle_follows_circle():
    steer, speed, dt, steps = 0.1, 8.0, 0.05, 100
    path = rk4(
        lambda x: np.asarray(bicycle(x, [steer, 0.0], VEHICLE)).ravel(),
        [0, 0, 0, speed],
        dt,
        steps,
    )
    radius = VEHICLE.wheelbase / np.tan(steer)
    angle = speed * dt * steps / radius
    expected = [radius * np.sin(angle), radius * (1 - np.cos(angle)), angle, speed]
    np.testing.assert_allclose(path[-1], expected, atol=1e-5)


@DRIVERS
def test_idm_free_road(driver):
    assert idm(car(speed=0), [], driver) == pytest.approx(driver.max_accel, abs=2e-3)
    assert idm(car(speed=driver.v_ref), [], driver) == pytest.approx(0, abs=2e-3)


@DRIVERS
def test_idm_matches_textbook_formula(driver):
    rng = np.random.default_rng(0)
    checked = 0
    for _ in range(300):
        v, v_lead, gap = rng.uniform(1, 12), rng.uniform(1, 12), rng.uniform(3, 40)
        root = 2 * np.sqrt(driver.max_accel * driver.comfort_decel)
        desired = driver.min_gap + max(0, v * driver.time_headway + v * (v - v_lead) / root)
        expected = driver.max_accel * (1 - (v / driver.v_ref) ** 4 - (desired / gap) ** 2)
        if expected < -0.8 * MAX_BRAKING:
            continue
        checked += 1
        actual = idm(car(speed=v), [car(x=gap + VEHICLE.length, speed=v_lead)], driver)
        assert actual == pytest.approx(expected, abs=0.05)
    assert checked > 200


@DRIVERS
@pytest.mark.parametrize(
    "other",
    [car(x=-10, speed=15), car(x=10, y=-LANE, speed=0), car(x=130, speed=0)],
    ids=["behind", "other lane", "out of range"],
)
def test_idm_ignores_irrelevant_vehicles(driver, other):
    assert idm(car(), [other], driver) == pytest.approx(idm(car(), [], driver), abs=1e-3)


@DRIVERS
def test_idm_braking_is_bounded(driver):
    for x in (0.0, 1.0, 4.5, 6.0):
        value = idm(car(speed=12), [car(x=x, speed=0)], driver)
        assert np.isfinite(value) and value >= -MAX_BRAKING


@DRIVERS
@pytest.mark.parametrize("start_y", [LANE + 1.0, LANE - 1.0, -LANE])
def test_pure_pursuit_converges_to_lane_center(driver, start_y):
    def closed_loop(x):
        steer = pure_pursuit_steering(x, LANE, driver, VEHICLE)
        return np.asarray(bicycle(x, [steer, 0.0], VEHICLE)).ravel()

    path = rk4(closed_loop, car(y=start_y), 0.1, 120)
    assert abs(path[-1, 1] - LANE) < 0.02
    assert abs(path[-1, 2]) < 0.01
    overshoot = -np.sign(start_y - LANE) * (path[:, 1] - LANE)
    assert overshoot.max() < 0.15 * abs(start_y - LANE)


@DRIVERS
def test_joint_dynamics_derivatives(driver):
    """Automatic derivatives stay finite, also in contact, and match finite differences."""
    scenario = Scenario(driver=driver)
    f = joint_dynamics(scenario)
    x, u, w = (ca.SX.sym(n, f.numel_in(i)) for i, n in enumerate("xuw"))
    jacobian = ca.Function("df", [x, u, w], [ca.jacobian(f(x, u, w), ca.vertcat(x, u, w))])
    rng = np.random.default_rng(1)
    for _ in range(50):
        point = np.concatenate(
            [
                *(
                    rng.uniform([0, -3.5, -0.4, 0], [15, 3.5, 0.4, 15])
                    for _ in range(scenario.n_traffic + 1)
                ),
                rng.uniform(-0.1, 0.1, 2 + 2 * scenario.n_traffic),
            ]
        )

        def evaluate(p):
            return np.asarray(f(p[:12], p[12:14], p[14:])).ravel()

        exact = np.asarray(jacobian(point[:12], point[12:14], point[14:]))
        assert np.all(np.isfinite(exact))
        eps = 1e-6
        numeric = np.stack(
            [(evaluate(point + d) - evaluate(point - d)) / (2 * eps) for d in eps * np.eye(18)],
            axis=1,
        )
        np.testing.assert_allclose(exact, numeric, rtol=1e-3, atol=1e-3)


def test_disturbance_acts_on_the_matching_vehicle():
    scenario = Scenario()
    f = joint_dynamics(scenario)
    x0 = scenario.nominal_initial_state
    nominal = np.asarray(f(x0, [0, 0], np.zeros(4))).ravel()
    disturbed = np.asarray(f(x0, [0, 0], [0, 0, 0, 0.5])).ravel()
    np.testing.assert_allclose(disturbed - nominal, 0.5 * np.eye(12)[11], atol=1e-12)


@DRIVERS
def test_undisturbed_scenario_is_collision_free(driver):
    scenario = Scenario(driver=driver)
    f = joint_dynamics(scenario)
    path = rk4(
        lambda x: np.asarray(f(x, [0, 0], np.zeros(4))).ravel(),
        scenario.nominal_initial_state,
        scenario.dt,
        scenario.steps,
    )
    for state in path:
        ego, rear, front = (footprint(s[:2], s[2]) for s in state.reshape(3, 4))
        assert not ego.intersects(rear) and not ego.intersects(front)
    goal = scenario.ego_goal
    ego_final = path[-1, :4]
    assert np.all(ego_final >= goal.lower) and np.all(ego_final <= goal.upper)
