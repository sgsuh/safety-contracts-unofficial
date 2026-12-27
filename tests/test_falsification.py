from dataclasses import replace

import numpy as np
import pytest

from helpers import footprint
from safety_contracts.contract import Contract
from safety_contracts.falsification import find_counterexample, solve_collision, verify
from safety_contracts.parameters import Scenario
from safety_contracts.simulation import simulate

SCENARIO = Scenario()
STEPS = SCENARIO.steps


def gap_contract(gap):
    """Keep a bumper gap to the undisturbed positions of both traffic cars."""
    traffic = simulate(SCENARIO, np.zeros((STEPS + 1, 4))).states[0, :, 1:, 0]
    margin = SCENARIO.vehicle.length + gap
    contract = Contract.unrestricted(STEPS)
    for k in range(1, STEPS + 1):
        contract = contract.with_halfspace(k, [-1, 0, 0, 0], -(traffic[k, 0] + margin))
        contract = contract.with_halfspace(k, [1, 0, 0, 0], traffic[k, 1] - margin)
    return contract


@pytest.fixture(scope="module")
def free():
    contract = Contract.unrestricted(STEPS)
    return find_counterexample(SCENARIO, contract, collision_steps=(STEPS,))


@pytest.fixture(scope="module")
def restricted():
    return find_counterexample(SCENARIO, gap_contract(2.0), collision_steps=(STEPS,))


def best_cost(attempts, vehicle):
    return min(a.counterexample.cost for a in attempts if a.vehicle == vehicle and a.counterexample)


def test_contract_operations():
    contract = Contract.unrestricted(2).with_halfspace(1, [1, 0, 0, 0], 5.0)
    path = np.zeros((3, 4))
    assert contract.violation(path) == -5
    path[1, 0] = 7
    assert contract.violation(path) == 2
    assert Contract.unrestricted(2).violation(path) == -np.inf


def test_collision_without_contract_needs_no_disturbance(free):
    best, attempts = free
    # The rear collision is only this likely if poor local optima are avoided.
    for vehicle in (1, 2):
        assert best_cost(attempts, vehicle) < 0.01
    assert best.log_likelihood == pytest.approx(-224.2, abs=0.1)


def test_contract_makes_collisions_less_likely(free, restricted):
    for vehicle in (1, 2):
        assert best_cost(restricted[1], vehicle) > best_cost(free[1], vehicle) + 5


def test_counterexamples_satisfy_all_constraints(restricted):
    contract = gap_contract(2.0)
    found = [a.counterexample for a in restricted[1] if a.counterexample]
    assert len(found) >= 10
    tol = 1e-5
    for c in found:
        ego, other = c.states[c.collision_step, [0, c.vehicle]]
        assert footprint(ego[:2], ego[2]).intersects(footprint(other[:2], other[2]))
        assert contract.violation(c.states[:, 0]) < tol
        assert np.all(c.ego_inputs >= np.array(SCENARIO.ego_input_lower) - tol)
        assert np.all(c.ego_inputs <= np.array(SCENARIO.ego_input_upper) + tol)
        assert np.all(c.states[0, 0] >= np.array(SCENARIO.ego_initial.lower) - tol)
        assert np.all(c.states[0, 0] <= np.array(SCENARIO.ego_initial.upper) + tol)
        assert np.abs(c.states[1:, :, 1]).max() < SCENARIO.max_lateral_position + tol
        assert np.abs(c.states[..., 2]).max() < SCENARIO.heading_limit + tol
        assert c.states[..., 3].min() > -tol


def test_verification_rejects_wrong_disturbances(restricted):
    best = restricted[0]
    assert verify(best, SCENARIO)
    assert not verify(replace(best, disturbances=0 * best.disturbances), SCENARIO)


def test_early_collision_is_padded_to_the_full_horizon():
    contract = Contract.unrestricted(STEPS)
    result = solve_collision(SCENARIO, contract, vehicle=2, collision_step=30).counterexample
    assert result.states.shape == (STEPS + 1, 3, 4)
    assert not result.disturbances[31:].any()
    # No jump where the undisturbed continuation starts.
    speeds = np.diff(result.states[:, :, 0], axis=0) / SCENARIO.dt
    assert np.abs(np.diff(speeds, axis=0)).max() < 1.0


def test_infeasible_contract_yields_no_counterexample():
    contract = Contract.unrestricted(STEPS).with_halfspace(10, [1, 0, 0, 0], 0.0)
    attempt = solve_collision(SCENARIO, contract, vehicle=2, collision_step=STEPS)
    assert attempt.counterexample is None
    assert "Infeasible" in attempt.status or "Restoration" in attempt.status
