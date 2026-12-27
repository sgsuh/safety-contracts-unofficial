import numpy as np
import pytest
from shapely import Point
from shapely.affinity import translate

from helpers import VEHICLE, footprint
from safety_contracts.falsification import solve_collision
from safety_contracts.parameters import Scenario
from safety_contracts.reachability import obstacle, update_contract
from safety_contracts.rules import NO_RULES, RELAXED, STRICT, initial_contract

SCENARIO = Scenario()
STEPS = SCENARIO.steps
RULESETS = {"strict": STRICT, "relaxed": RELAXED}


@pytest.fixture(scope="module")
def counterexamples():
    return {
        name: solve_collision(
            SCENARIO, initial_contract(SCENARIO, rules), vehicle=2, collision_step=STEPS
        ).counterexample
        for name, rules in RULESETS.items()
    }


@pytest.fixture(scope="module")
def updates(counterexamples):
    """Both rule sets, updated with the same traffic."""
    traffic = counterexamples["strict"].states[:, 1:]
    return {
        name: update_contract(SCENARIO, initial_contract(SCENARIO, rules), traffic, rules)
        for name, rules in RULESETS.items()
    }


def swept(state, rear, front):
    """Footprint of a traffic vehicle extended along the road, built independently."""
    body = footprint(state[:2], state[2])
    return translate(body, -rear).union(translate(body, front)).convex_hull


def random_states(reach_result, k, rng, count=30):
    vertices = reach_result.safe_sets[k].vertices
    return rng.dirichlet(np.full(len(vertices), 0.1), count) @ vertices


@pytest.mark.parametrize("name", RULESETS)
def test_initial_contract(name):
    contract = initial_contract(SCENARIO, RULESETS[name])
    in_right_lane = [30, -1.75, 0, 10]
    cases = {
        "right lane": (in_right_lane, True),
        "body crosses the centerline": ([30, -0.8, 0, 10], name == "relaxed"),
        "left lane": ([30, 1.75, 0, 10], name == "relaxed"),
        "too slow": ([30, -1.75, 0, 4], False),
        "too fast": ([30, -1.75, 0, 16], False),
    }
    for label, (state, allowed) in cases.items():
        path = np.tile(np.array(in_right_lane, dtype=float), (STEPS + 1, 1))
        path[17] = state
        assert (contract.violation(path) <= 0) == allowed, label


def test_initial_set_satisfies_the_strict_contract():
    contract = initial_contract(SCENARIO, STRICT)
    for corner in (SCENARIO.ego_initial.lower, SCENARIO.ego_initial.upper):
        assert np.all(contract.normals[0] @ corner <= contract.offsets[0])


def test_no_rules_adds_nothing():
    assert not any(len(b) for b in initial_contract(SCENARIO, NO_RULES).offsets)
    assert NO_RULES.extensions(12.0) == (0, 0)
    assert STRICT.extensions(12.0) == (6, 6)
    assert RELAXED.extensions(12.0) == (6, 0)


def test_extended_obstacle_contains_all_gap_violations():
    rng = np.random.default_rng(0)
    hits = misses = 0
    for _ in range(40):
        other = rng.uniform([0, -2, -0.3, 0], [0, 2, 0.3, 1])
        heading_range = np.sort(rng.uniform(-0.5, 0.5, 2))
        extensions = rng.uniform(0, 8, 2)
        region = obstacle(other, heading_range, VEHICLE, extensions)
        for _ in range(50):
            p, heading = rng.uniform([-16, -6], [16, 6]), rng.uniform(*heading_range)
            if footprint(p, heading).intersects(swept(other, *extensions)):
                hits += 1
                assert region.buffer(1e-9).covers(Point(p))
            else:
                misses += not region.covers(Point(p))
    assert hits > 200 and misses > 200


def test_counterexamples_obey_the_ego_rules(counterexamples):
    for name, rules in RULESETS.items():
        path = counterexamples[name].states[:, 0]
        assert initial_contract(SCENARIO, rules).violation(path) < 1e-5


def test_updated_contracts_keep_the_required_gaps(counterexamples, updates):
    rng = np.random.default_rng(1)
    traffic = counterexamples["strict"].states[:, 1:]
    relaxed_ignores_rule_3 = False
    for k in range(STEPS + 1):
        for name, rules in RULESETS.items():
            for state in random_states(updates[name], k, rng):
                ego = footprint(state[:2], state[2]).buffer(-1e-6)
                for other in traffic[k]:
                    assert not ego.intersects(swept(other, *rules.extensions(state[3])))
                    if name == "relaxed":
                        strict_zone = swept(other, *STRICT.extensions(state[3]))
                        relaxed_ignores_rule_3 |= ego.intersects(strict_zone)
    assert relaxed_ignores_rule_3


def test_strict_rules_give_smaller_sets(updates):
    areas = {n: [s.footprint().area for s in r.safe_sets] for n, r in updates.items()}
    assert len(areas["strict"]) == len(areas["relaxed"]) == STEPS + 1
    assert np.all(np.array(areas["strict"]) <= np.array(areas["relaxed"]) + 1e-6)
    assert areas["strict"][-1] < 0.5 * areas["relaxed"][-1]
