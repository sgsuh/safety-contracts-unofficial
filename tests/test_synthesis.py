import json

import numpy as np
import pytest

from safety_contracts import synthesis
from safety_contracts.contract import Contract
from safety_contracts.falsification import Counterexample, solve_collision
from safety_contracts.parameters import Scenario
from safety_contracts.rules import NO_RULES, RELAXED, STRICT, RuleSet
from safety_contracts.simulation import simulate
from safety_contracts.synthesis import synthesize

SCENARIO = Scenario()
STEPS = SCENARIO.steps


@pytest.fixture(scope="module")
def collision():
    """A real collision with the front car under no contract."""
    return solve_collision(
        SCENARIO, Contract.unrestricted(STEPS), vehicle=2, collision_step=STEPS
    ).counterexample


def scripted(monkeypatch, outcomes):
    """Replace the falsification by a fixed list of outcomes and record the contracts used."""
    contracts, remaining = [], iter(outcomes)

    def fake(scenario, contract, collision_steps, pool):
        contracts.append(contract)
        return next(remaining), []

    monkeypatch.setattr(synthesis, "find_counterexample", fake)
    return contracts


def with_likelihood(c: Counterexample, value: float) -> Counterexample:
    return Counterexample(**{**vars(c), "log_likelihood": value})


def test_stops_when_nothing_is_found(monkeypatch):
    scripted(monkeypatch, [None])
    result = synthesize(SCENARIO, RELAXED, workers=1)
    assert result.stop_reason == synthesis.NONE_FOUND and result.success
    assert not result.iterations


def test_unlikely_counterexample_still_updates_the_contract(monkeypatch, collision):
    contracts = scripted(monkeypatch, [with_likelihood(collision, -400.0)])
    result = synthesize(SCENARIO, NO_RULES, workers=1)
    assert result.stop_reason == synthesis.UNLIKELY and result.success
    assert len(result.iterations) == 1
    assert contracts[0].violation(collision.states[:, 0]) <= 0
    assert result.contract.violation(collision.states[:, 0]) > 0


def test_final_update_can_be_skipped(monkeypatch, collision):
    """Likely counterexamples still update the contract, the unlikely one does not."""
    unlikely = with_likelihood(collision, -400.0)
    contracts = scripted(monkeypatch, [collision, unlikely])
    seen = []
    result = synthesize(
        SCENARIO,
        NO_RULES,
        workers=1,
        final_update=False,
        on_iteration=lambda index, iteration: seen.append(index),
    )
    assert result.stop_reason == synthesis.UNLIKELY and result.success
    assert seen == [0, 1] and len(result.iterations) == 2
    assert contracts[1].violation(collision.states[:, 0]) > 0
    assert result.contract is contracts[1]
    assert result.iterations[1].counterexample is unlikely


def test_final_update_can_be_skipped_at_the_first_iteration(monkeypatch, collision):
    contracts = scripted(monkeypatch, [with_likelihood(collision, -400.0)])
    result = synthesize(SCENARIO, NO_RULES, workers=1, final_update=False)
    assert result.stop_reason == synthesis.UNLIKELY
    assert result.contract is contracts[0]


def test_iteration_limit_is_not_a_success(monkeypatch, collision):
    scripted(monkeypatch, [collision])
    result = synthesize(SCENARIO, NO_RULES, max_iterations=1, workers=1)
    assert result.stop_reason == synthesis.MAX_ITERATIONS and not result.success


def test_blocked_road_gives_an_empty_contract(monkeypatch, collision):
    """Traffic that leaves no gap in the lane, under rules that forbid leaving it."""
    states = collision.states.copy()
    states[:, 1, 0] = states[:, 2, 0] - 6.0
    states[:, 1, 1:] = states[:, 2, 1:]
    states[:30, 1:] = collision.states[:30, 1:]
    wide = RuleSet(safe_time_gap=6.0)
    scripted(monkeypatch, [Counterexample(**{**vars(collision), "states": states})])
    result = synthesize(SCENARIO, wide, workers=1)
    assert result.stop_reason == synthesis.EMPTY
    assert not result.success and not result.goal_reachable
    assert result.iterations[-1].final_area == 0
    json.dumps(result.to_dict())


def test_contradictory_rules_stop_immediately():
    result = synthesize(SCENARIO, RuleSet(traffic_speed=30.0, speed_tolerance=1.0), workers=1)
    assert result.stop_reason == synthesis.EMPTY and not result.iterations


def test_synthesis_end_to_end(tmp_path):
    seen = []
    result = synthesize(
        SCENARIO,
        STRICT,
        collision_steps=(STEPS,),
        max_iterations=2,
        on_iteration=lambda index, iteration: seen.append(index),
    )
    assert seen == list(range(len(result.iterations))) and seen
    # Every counterexample obeys the contract of its iteration and violates all later ones.
    contract = result.initial.contract
    for iteration in result.iterations:
        path = iteration.counterexample.states[:, 0]
        assert contract.violation(path) < 1e-5
        contract = iteration.reach.contract
        assert contract.violation(path) > 0
        assert result.contract.violation(path) > 0
    # Areas never grow.
    areas = [result.initial.safe_sets[-1].footprint().area]
    areas += [iteration.final_area for iteration in result.iterations]
    assert np.all(np.diff(areas) <= 1e-6)

    path = tmp_path / "nested" / "result.json"
    result.save(path)
    data = json.loads(path.read_text())
    first = data["iterations"][0]
    replay = simulate(
        SCENARIO,
        np.array(first["disturbances"]),
        np.array(first["ego_inputs"]),
        np.array(first["states"][0]).ravel(),
        saturate=False,
    )
    np.testing.assert_allclose(replay.states[0], first["states"], atol=0.05)
