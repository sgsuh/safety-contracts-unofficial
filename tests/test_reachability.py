import numpy as np
import pytest
from shapely import Point, box

from helpers import VEHICLE, footprint
from safety_contracts.contract import Contract
from safety_contracts.falsification import solve_collision
from safety_contracts.parameters import Scenario
from safety_contracts.reachability import (
    Polytope,
    best_halfspace,
    initial_set,
    obstacle,
    update_contract,
)
from safety_contracts.simulation import simulate

SCENARIO = Scenario()
STEPS = SCENARIO.steps
FREE = Contract.unrestricted(STEPS)


@pytest.fixture(scope="module")
def free():
    return update_contract(SCENARIO, FREE)


@pytest.fixture(scope="module")
def counterexample():
    return solve_collision(SCENARIO, FREE, vehicle=2, collision_step=45).counterexample


@pytest.fixture(scope="module")
def updated(counterexample):
    k = counterexample.collision_step
    return update_contract(SCENARIO, FREE, counterexample.states[: k + 1, 1:])


def random_ego_paths(rng, samples):
    """Ego paths with varied inputs, cut at the first violation of a state limit."""
    lower, upper = np.array(SCENARIO.ego_input_lower), np.array(SCENARIO.ego_input_upper)
    t = np.linspace(0, 1, STEPS + 1)[:, None]
    for i in range(samples):
        if i % 2:  # piecewise constant, often at the limits
            pieces = rng.choice([0, 0.5, 1], (rng.integers(2, 13), 2))
            pieces[:, 0] = pieces[:, 0] * 0.6 + 0.2 if rng.random() < 0.5 else pieces[:, 0]
            level = pieces[(t[:, 0] * (len(pieces) - 1e-9)).astype(int)]
        else:  # smooth, balanced steering that stays on the road for longer
            phase, turns = rng.uniform(0, 1), rng.integers(1, 4)
            wave = np.sin(2 * np.pi * (turns * t + phase)) * rng.uniform(0, 1)
            level = np.hstack([(wave + 1) / 2, np.full_like(t, rng.uniform())])
        u = lower + level * (upper - lower)
        x0 = SCENARIO.nominal_initial_state
        ini = SCENARIO.ego_initial
        x0[:4] = np.where(rng.random(4) < 0.5, ini.lower, rng.uniform(ini.lower, ini.upper))
        path = simulate(SCENARIO, np.zeros((STEPS + 1, 4)), u, x0).states[0, :, 0]
        bad = (
            (np.abs(path[:, 1]) > SCENARIO.max_lateral_position)
            | (np.abs(path[:, 2]) > SCENARIO.heading_limit)
            | (path[:, 3] <= 0)
            | (path[:, 3] > SCENARIO.speed_limit)
        )
        yield path[: np.argmax(bad)] if bad.any() else path


def test_polytope_basics():
    cube = Polytope.from_box([0, 0, 0, 0], [1, 2, 3, 4])
    assert len(np.unique(cube.vertices.round(9), axis=0)) == 16
    cut = cube.intersect([[1, 1, 0, 0]], [1])
    assert cut.footprint().area == pytest.approx(0.5)
    np.testing.assert_allclose(cut.support([[0, 1, 0, 0], [-1, 0, 0, 1]]), [1, 4])
    assert cube.intersect([[1, 0, 0, 0]], [-0.1]).is_empty
    assert not cube.is_empty


def test_reachable_sets_contain_random_trajectories(free):
    assert len(free.safe_sets) == STEPS + 1
    paths = list(random_ego_paths(np.random.default_rng(0), 400))
    for k, reachable in enumerate(free.safe_sets):
        assert np.all(reachable.contains([path[k] for path in paths if len(path) > k])), k
    # The check is only meaningful if many paths cover the full horizon.
    assert sum(len(path) == STEPS + 1 for path in paths) > 50


def test_reachable_sets_are_tight_along_the_road(free):
    """Compare with the exact longitudinal extremes of straight driving."""
    ini, a_min, a_max = (
        SCENARIO.ego_initial,
        *(SCENARIO.ego_input_lower[1], SCENARIO.ego_input_upper[1]),
    )
    for k in (15, 30, 60):
        t = k * SCENARIO.dt
        t_cap = min(t, (SCENARIO.speed_limit - ini.upper[3]) / a_max)
        front = ini.upper[0] + ini.upper[3] * t_cap + a_max * t_cap**2 / 2
        front += SCENARIO.speed_limit * (t - t_cap)
        t_stop = min(t, ini.lower[3] / -a_min)
        rear = ini.lower[0] + ini.lower[3] * t_stop + a_min * t_stop**2 / 2
        lower, upper = free.safe_sets[k].bounds()
        assert front - 1e-6 <= upper[0] <= front + 0.5
        assert rear - 1.5 <= lower[0] <= rear + 1e-6


def test_obstacle_contains_all_collisions():
    rng = np.random.default_rng(1)
    hits = misses = 0
    for _ in range(40):
        other = rng.uniform([0, -2, -0.5, 0], [0, 2, 0.5, 1])
        heading_range = np.sort(rng.uniform(-0.5, 0.5, 2))
        region = obstacle(other, heading_range, VEHICLE)
        for _ in range(50):
            p, heading = rng.uniform([-7, -6], [7, 6]), rng.uniform(*heading_range)
            if footprint(p, heading).intersects(footprint(other[:2], other[2])):
                hits += 1
                assert region.buffer(1e-9).covers(Point(p))
            else:
                misses += not region.covers(Point(p))
    assert hits > 200 and misses > 200


def test_best_halfspace_keeps_the_larger_side():
    normal, offset, area = best_halfspace(box(0, 0, 10, 2), box(6, -1, 7, 3))
    np.testing.assert_allclose([*normal, offset, area], [1, 0, 6, 12], atol=1e-12)


def test_update_excludes_the_counterexample(updated, counterexample):
    k = counterexample.collision_step
    assert not updated.is_empty
    path = counterexample.states[:, 0]
    normals, offsets = updated.contract.normals[k], updated.contract.offsets[k]
    assert (normals @ path[k] - offsets).max() > 1e-3
    assert not any(len(b) for b in updated.contract.offsets[k + 1 :])


def test_safe_sets_avoid_the_traffic(updated, counterexample):
    rng = np.random.default_rng(2)
    constrained = 0
    for k in range(counterexample.collision_step + 1):
        constrained += len(updated.contract.offsets[k]) > 0
        vertices = updated.safe_sets[k].vertices
        states = rng.dirichlet(np.full(len(vertices), 0.1), 20) @ vertices
        for state in states:
            ego = footprint(state[:2], state[2]).buffer(-1e-6)
            for other in counterexample.states[k, 1:]:
                assert not ego.intersects(footprint(other[:2], other[2]))
    assert constrained > 5


def test_update_only_shrinks_sets_and_keeps_old_constraints(free, updated, counterexample):
    for k in range(STEPS + 1):
        assert np.all(free.safe_sets[k].contains(updated.safe_sets[k].vertices, 1e-6))
    again = update_contract(SCENARIO, updated.contract, counterexample.states[:46, 1:])
    # The same traffic does not add constraints a second time, beyond rounding.
    for k in range(STEPS + 1):
        n = len(updated.contract.offsets[k])
        np.testing.assert_array_equal(again.contract.normals[k][:n], updated.contract.normals[k])
        assert again.safe_sets[k].footprint().area == pytest.approx(
            updated.safe_sets[k].footprint().area, rel=1e-3
        )


def test_goal_check_and_empty_contract(free):
    assert free.reaches(SCENARIO.ego_goal)
    behind = FREE.with_halfspace(STEPS, [1, 0, 0, 0], 60.0)
    assert not update_contract(SCENARIO, behind).reaches(SCENARIO.ego_goal)
    blocked = update_contract(SCENARIO, FREE.with_halfspace(20, [1, 0, 0, 0], 0.0))
    assert blocked.is_empty and len(blocked.safe_sets) == 21
    assert not blocked.reaches(SCENARIO.ego_goal)


def test_initial_set_contains_flat_initial_box():
    assert np.all(
        initial_set(SCENARIO).contains([SCENARIO.ego_initial.lower, SCENARIO.ego_initial.upper])
    )
