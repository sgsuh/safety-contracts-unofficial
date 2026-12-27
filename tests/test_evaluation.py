import numpy as np
import pytest

from helpers import footprint
from safety_contracts.contract import Contract
from safety_contracts.evaluation import (
    Planner,
    drive,
    refine,
    sample_targets,
    smooth_disturbances,
)
from safety_contracts.falsification import solve_collision
from safety_contracts.geometry import footprints_overlap
from safety_contracts.parameters import Scenario
from safety_contracts.reachability import update_contract
from safety_contracts.simulation import disturbance_cost, first_collision

SCENARIO = Scenario()
STEPS = SCENARIO.steps
CALM = np.zeros((1, STEPS + 1, 4))


@pytest.fixture(scope="module")
def contract():
    """Contract after one collision with the front car."""
    free = Contract.unrestricted(STEPS)
    collision = solve_collision(SCENARIO, free, vehicle=2, collision_step=STEPS).counterexample
    return update_contract(SCENARIO, free, collision.states[:, 1:]).contract


def test_plans_obey_contract_and_limits(contract):
    planner = Planner(SCENARIO, contract, reach_goal=False)
    for target in sample_targets(SCENARIO, 5, np.random.default_rng(0)):
        plan = planner.plan(target)
        assert contract.violation(plan.states) < 1e-6
        assert np.all(plan.states[0] >= np.array(SCENARIO.ego_initial.lower) - 1e-6)
        assert np.all(plan.states[0] <= np.array(SCENARIO.ego_initial.upper) + 1e-6)
        assert np.all(plan.inputs >= np.array(SCENARIO.ego_input_lower) - 1e-6)
        assert np.all(plan.inputs <= np.array(SCENARIO.ego_input_upper) + 1e-6)


def test_goal_plan_ends_in_the_goal():
    plan = Planner(SCENARIO, Contract.unrestricted(STEPS), reach_goal=True).plan([0, 70, 0])
    assert np.all(plan.states[-1] >= np.array(SCENARIO.ego_goal.lower) - 1e-6)
    assert np.all(plan.states[-1] <= np.array(SCENARIO.ego_goal.upper) + 1e-6)


def test_impossible_contract_gives_no_plan():
    impossible = Contract.unrestricted(STEPS).with_halfspace(30, [1, 0, 0, 0], 0.0)
    assert Planner(SCENARIO, impossible, reach_goal=False).plan([0, 70, 0]) is None


def test_contract_prevents_a_collision(contract):
    """Driving into the front car collides without the contract, but not with it."""
    target = [-1.75, 95.0, -1.75]
    reckless = Planner(SCENARIO, Contract.unrestricted(STEPS), reach_goal=False).plan(target)
    careful = Planner(SCENARIO, contract, reach_goal=False).plan(target)
    assert drive(SCENARIO, reckless, CALM).at_steps.all()
    result = drive(SCENARIO, careful, CALM)
    assert not result.anytime.any() and result.regular.all()


def test_irregular_traffic_is_flagged():
    plan = Planner(SCENARIO, Contract.unrestricted(STEPS), reach_goal=True).plan([0, 70, 0])
    spin = np.zeros((2, STEPS + 1, 4))
    spin[1, :, 2] = 0.3  # the front car keeps steering to the left
    assert drive(SCENARIO, plan, spin).regular.tolist() == [True, False]


def test_smooth_disturbances_have_the_requested_cost():
    w = smooth_disturbances(SCENARIO, 20, 160.0, np.random.default_rng(1))
    assert w.shape == (20, STEPS + 1, 4)
    np.testing.assert_allclose(disturbance_cost(w, SCENARIO), 160.0)


def test_refine_finds_collisions_between_steps():
    """Two cars cross within one time step without overlapping at either end."""
    states = np.zeros((1, 2, 3, 4))
    states[0, :, 0, :2] = [[-6, 0], [6, 0]]
    states[0, :, 1, :2] = [[0, 0], [0, 0]]
    states[0, :, 2, :2] = 100
    assert first_collision(states, SCENARIO).tolist() == [[-1, -1]]
    fine = refine(states, 8)
    assert fine.shape == (1, 9, 3, 4)
    np.testing.assert_array_equal(fine[:, ::8], states)
    assert (first_collision(fine, SCENARIO)[0] >= 0).tolist() == [True, False]


def test_overlap_prefilter_changes_nothing():
    rng = np.random.default_rng(2)
    a = rng.uniform([-4, -4, -3, 0], [4, 4, 3, 1], (400, 4))
    b = rng.uniform([-4, -4, -3, 0], [4, 4, 3, 1], (400, 4))
    expected = [
        footprint(p[:2], p[2]).intersects(footprint(q[:2], q[2])) for p, q in zip(a, b, strict=True)
    ]
    np.testing.assert_array_equal(footprints_overlap(a, b, SCENARIO.vehicle), expected)
    assert 50 < sum(expected) < 350
