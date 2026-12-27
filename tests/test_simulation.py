import numpy as np
import pytest
from shapely import Point

from helpers import footprint
from safety_contracts.geometry import footprints_overlap, halfspaces_to_polygon
from safety_contracts.parameters import AGGRESSIVE, NORMAL, Scenario, VehicleParams
from safety_contracts.simulation import (
    disturbance_cost,
    first_collision,
    normalized_log_likelihood,
    sample_disturbances,
    simulate,
    step_function,
)

DRIVERS = pytest.mark.parametrize("driver", [NORMAL, AGGRESSIVE], ids=["normal", "aggressive"])


@DRIVERS
def test_sampled_disturbances_match_the_variance(driver):
    scenario = Scenario(driver=driver)
    w = sample_disturbances(scenario, 2000, np.random.default_rng(0))
    expected = np.tile([driver.steer_variance, driver.accel_variance], 2)
    np.testing.assert_allclose(w.reshape(-1, 4).var(axis=0), expected, rtol=0.03)
    # J is chi-square distributed with one degree of freedom per disturbance value.
    assert disturbance_cost(w, scenario).mean() == pytest.approx(244, rel=0.02)


def test_likelihood_matches_paper_figure_without_disturbance():
    scenario = Scenario()
    assert normalized_log_likelihood(np.zeros((61, 4)), scenario) == pytest.approx(-224.2, abs=0.1)


@DRIVERS
def test_batch_equals_single_rollouts_and_is_reproducible(driver):
    scenario = Scenario(driver=driver)
    w = sample_disturbances(scenario, 3, np.random.default_rng(1))
    original = w.copy()
    batch = simulate(scenario, w)
    np.testing.assert_array_equal(w, original)
    for i in range(3):
        single = simulate(scenario, w[i])
        np.testing.assert_allclose(single.states[0], batch.states[i], atol=1e-9)


@DRIVERS
def test_rollout_respects_limits_and_reported_disturbance(driver):
    scenario = Scenario(driver=driver)
    w = sample_disturbances(scenario, 20, np.random.default_rng(2))
    rollout = simulate(scenario, w)
    assert np.all(np.isfinite(rollout.states))
    assert rollout.states[..., 3].min() >= 0
    # Saturation only ever changes the steering disturbance.
    np.testing.assert_array_equal(rollout.disturbances[..., 1::2], w[..., 1::2])
    # The reported disturbances reproduce the trajectory wherever speeds were not clipped.
    step = step_function(scenario, substeps=16)
    x, applied = rollout.states.reshape(20, 61, 12), rollout.disturbances
    zero = np.zeros((2, 20))
    for k in range(60):
        expected = np.asarray(step(x[:, k].T, zero, zero, applied[:, k].T, applied[:, k + 1].T)).T
        moving = (x[:, k + 1, 3::4] > 0).all(axis=1)
        np.testing.assert_allclose(x[moving, k + 1], expected[moving], atol=1e-3)


def test_ego_inputs_are_applied():
    scenario = Scenario()
    u = np.tile([0.0, 1.0], (61, 1))
    ego = simulate(scenario, np.zeros((61, 4)), ego_inputs=u).states[0, -1, 0]
    np.testing.assert_allclose(ego, [25.5 + 48 + 4.8**2 / 2, -1.8, 0, 14.8], atol=1e-9)
    with pytest.raises(ValueError):
        simulate(scenario, np.zeros((61, 4)), ego_inputs=u[:-1])


def test_collision_detection():
    scenario = Scenario()
    initial_state = [11.2, -1.75, 0, 2, 6.5, -1.75, 0, 12, 43, -1.75, 0, 10]
    states = simulate(scenario, np.zeros((61, 4)), initial_state=initial_state).states
    rear, front = first_collision(states, scenario)[0]
    assert rear > 0 and front == -1
    for k, state in enumerate(states[0, : rear + 1]):
        ego, other = (footprint(s[:2], s[2]) for s in state[:2])
        assert ego.intersects(other) == (k == rear)


def test_footprint_overlap_matches_independent_check():
    rng = np.random.default_rng(3)
    a, b = rng.uniform([-3, -3, -3, 0], [3, 3, 3, 1], (2, 300, 4))
    expected = [
        footprint(p[:2], p[2]).intersects(footprint(q[:2], q[2])) for p, q in zip(a, b, strict=True)
    ]
    np.testing.assert_array_equal(footprints_overlap(a, b, VehicleParams()), expected)
    assert 0 < np.sum(expected) < 300


def test_halfspaces_to_polygon():
    rng = np.random.default_rng(4)
    bounds = (0, -3, 80, 3)
    for _ in range(50):
        normals = rng.normal(size=(3, 2))
        offsets = np.einsum("ij,ij->i", normals, rng.uniform([0, -3], [80, 3], (3, 2)))
        polygon = halfspaces_to_polygon(normals, offsets, bounds)
        for point in rng.uniform([0, -3], [80, 3], (40, 2)):
            slack = (offsets - normals @ point).min()
            if abs(slack) > 1e-6:
                assert polygon.covers(Point(point)) == (slack > 0)
    assert halfspaces_to_polygon([[1, 0], [-1, 0]], [10, -20], bounds).is_empty
