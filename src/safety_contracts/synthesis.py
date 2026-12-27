"""Contract synthesis: alternate falsification and contract updates (Algorithm 1)."""

import json
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from safety_contracts.contract import Contract
from safety_contracts.falsification import (
    COLLISION_STEPS,
    Counterexample,
    find_counterexample,
    make_pool,
)
from safety_contracts.parameters import Scenario
from safety_contracts.reachability import ReachResult, update_contract
from safety_contracts.rules import RuleSet, initial_contract

# Read off Fig. 4 of the paper, for the normalized log-likelihood.
LOG_LIKELIHOOD_THRESHOLD = -305.0

UNLIKELY = "unlikely"  # the last counterexample is below the likelihood threshold
NONE_FOUND = "none found"  # falsification failed, which does not prove safety
EMPTY = "empty contract"  # inconclusive, no ego behavior is left
MAX_ITERATIONS = "iteration limit"


@dataclass(frozen=True)
class Iteration:
    counterexample: Counterexample
    reach: ReachResult  # after this iteration, including the update if there was one
    goal_reachable: bool

    @property
    def final_area(self) -> float:
        """Area of the safe reachable positions at the last time step, 0 if empty."""
        return 0.0 if self.reach.is_empty else self.reach.safe_sets[-1].footprint().area


@dataclass
class SynthesisResult:
    initial: ReachResult
    iterations: list[Iteration] = field(default_factory=list)
    stop_reason: str = MAX_ITERATIONS
    goal_reachable: bool = False

    @property
    def reach(self) -> ReachResult:
        return self.iterations[-1].reach if self.iterations else self.initial

    @property
    def contract(self) -> Contract:
        return self.reach.contract

    @property
    def success(self) -> bool:
        """A usable contract: no likely counterexample was found and the goal is reachable."""
        return self.stop_reason in (UNLIKELY, NONE_FOUND) and self.goal_reachable

    def to_dict(self) -> dict:
        """Plain data for storage as JSON."""
        return {
            "stop_reason": self.stop_reason,
            "goal_reachable": self.goal_reachable,
            "success": self.success,
            "initial_regions": _regions(self.initial),
            "iterations": [
                {
                    "vehicle": it.counterexample.vehicle,
                    "collision_step": it.counterexample.collision_step,
                    "cost": it.counterexample.cost,
                    "log_likelihood": it.counterexample.log_likelihood,
                    "final_area": it.final_area,
                    "goal_reachable": it.goal_reachable,
                    "states": it.counterexample.states.tolist(),
                    "ego_inputs": it.counterexample.ego_inputs.tolist(),
                    "disturbances": it.counterexample.disturbances.tolist(),
                    "regions": _regions(it.reach),
                }
                for it in self.iterations
            ],
            "contract": {
                "normals": [a.tolist() for a in self.contract.normals],
                "offsets": [b.tolist() for b in self.contract.offsets],
            },
        }

    def save(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict()))


def _regions(reach: ReachResult) -> list:
    """Corners of the safe reachable positions at every time step."""
    return [
        [] if s.is_empty else [list(p) for p in s.footprint().exterior.coords]
        for s in reach.safe_sets
    ]


def synthesize(
    scenario: Scenario,
    rules: RuleSet,
    threshold: float = LOG_LIKELIHOOD_THRESHOLD,
    max_iterations: int = 30,
    collision_steps: Sequence[int] = COLLISION_STEPS,
    workers: int = 8,
    final_update: bool = True,
    on_iteration: Callable[[int, Iteration], None] | None = None,
) -> SynthesisResult:
    """Build a contract that guards against all collisions above the likelihood threshold.

    As in the paper, the contract is also updated with the last counterexample, which is already
    below the threshold. Without `final_update`, this update is skipped: the contract then still
    allows that unlikely collision, but is less restrictive.
    """
    result = SynthesisResult(update_contract(scenario, initial_contract(scenario, rules)))
    if result.initial.is_empty:
        result.stop_reason = EMPTY
        return result

    with make_pool(workers) as pool:
        for index in range(max_iterations):
            counterexample, _ = find_counterexample(
                scenario, result.contract, collision_steps, pool
            )
            if counterexample is None:
                result.stop_reason = NONE_FOUND
                break
            unlikely = counterexample.log_likelihood < threshold
            if unlikely and not final_update:
                last = Iteration(
                    counterexample, result.reach, result.reach.reaches(scenario.ego_goal)
                )
                result.iterations.append(last)
                if on_iteration is not None:
                    on_iteration(index, last)
                result.stop_reason = UNLIKELY
                break
            k = counterexample.collision_step
            reach = update_contract(
                scenario, result.contract, counterexample.states[: k + 1, 1:], rules
            )
            if not reach.is_empty and reach.contract.violation(counterexample.states[:, 0]) <= 0:
                raise RuntimeError("The updated contract still allows the counterexample")
            result.iterations.append(
                Iteration(counterexample, reach, reach.reaches(scenario.ego_goal))
            )
            if on_iteration is not None:
                on_iteration(index, result.iterations[-1])
            if reach.is_empty:
                result.stop_reason = EMPTY
                break
            if unlikely:
                result.stop_reason = UNLIKELY
                break
    result.goal_reachable = result.reach.reaches(scenario.ego_goal)
    return result
