"""Drive ego plans that obey a contract through random traffic and count collisions."""

from dataclasses import dataclass

import casadi as ca
import numpy as np

from safety_contracts.contract import Contract
from safety_contracts.falsification import INPUT_WEIGHT
from safety_contracts.models import NU, NX, bicycle
from safety_contracts.parameters import Scenario
from safety_contracts.simulation import (
    disturbance_cost,
    disturbance_variance,
    first_collision,
    simulate,
)

# Range of the random targets at the last time step, wide enough to reach both traffic cars.
TARGET_X = (45.0, 100.0)


@dataclass(frozen=True)
class Plan:
    states: np.ndarray  # (T + 1, 4)
    inputs: np.ndarray  # (T + 1, 2)


class Planner:
    """Plans for the ego vehicle alone, under the contract and the state and input limits.

    The initial state is free within the initial set. The planner ignores the traffic: safety has
    to come from the contract.
    """

    def __init__(self, scenario: Scenario, contract: Contract, reach_goal: bool):
        n = scenario.steps
        self.opti = opti = ca.Opti()
        self.x, self.u = x, u = opti.variable(NX, n + 1), opti.variable(NU, n + 1)
        self.target = opti.parameter(3)  # y halfway, x and y at the end
        self.reach_goal = reach_goal
        self.scenario = scenario

        x_sym, u_sym = ca.SX.sym("x", NX), ca.SX.sym("u", NU)
        f = ca.Function("f", [x_sym, u_sym], [bicycle(x_sym, u_sym, scenario.vehicle)])
        h = scenario.dt
        rate = f.map(n + 1)(x, u)
        x0, x1, f0, f1 = x[:, :-1], x[:, 1:], rate[:, :-1], rate[:, 1:]
        middle = f.map(n)((x0 + x1) / 2 + h / 8 * (f0 - f1), (u[:, :-1] + u[:, 1:]) / 2)
        opti.subject_to(ca.vec(x1 - x0 - h / 6 * (f0 + 4 * middle + f1)) == 0)

        self._bound(x[:, 0], scenario.ego_initial.lower, scenario.ego_initial.upper)
        limits = np.array([scenario.max_lateral_position, scenario.heading_limit])
        for k in range(1, n + 1):
            opti.subject_to(opti.bounded(-limits, x[1:3, k], limits))
            opti.subject_to(opti.bounded(0, x[3, k], scenario.speed_limit))
        for k in range(n + 1):
            opti.subject_to(
                opti.bounded(scenario.ego_input_lower, u[:, k], scenario.ego_input_upper)
            )
            if len(contract.offsets[k]):
                opti.subject_to(contract.normals[k] @ x[:, k] <= contract.offsets[k])

        cost = INPUT_WEIGHT * ca.sumsqr(u) + 1e-2 * ca.sumsqr(u[:, 1:] - u[:, :-1])
        if reach_goal:
            self._bound(x[:, n], scenario.ego_goal.lower, scenario.ego_goal.upper)
            cost += ca.sumsqr(x[1, :] - scenario.road.right_lane_center) / n
        error = ca.vertcat(x[1, n // 2], x[0, n], x[1, n]) - self.target
        cost += (1e-2 if reach_goal else 1) * ca.sumsqr(error)
        opti.minimize(cost)
        options = {"print_level": 0, "sb": "yes", "max_iter": 300}
        opti.solver("ipopt", {"expand": True, "print_time": False}, options)

    def _bound(self, value, lower, upper):
        for j in range(NX):
            if lower[j] == upper[j]:
                self.opti.subject_to(value[j] == lower[j])
            else:
                self.opti.subject_to(self.opti.bounded(lower[j], value[j], upper[j]))

    def plan(self, target) -> Plan | None:
        """Plan towards the target, or return None if no plan is found."""
        n, start = self.scenario.steps, self.scenario.ego_initial.center
        guess = np.tile(start[:, None], n + 1)
        guess[0] += start[3] * self.scenario.dt * np.arange(n + 1)
        self.opti.set_value(self.target, target)
        self.opti.set_initial(self.x, guess)
        self.opti.set_initial(self.u, 0)
        try:
            solution = self.opti.solve()
        except RuntimeError:
            self.opti.stats()  # raises again if the solver never ran
            return None
        return Plan(solution.value(self.x).T, solution.value(self.u).T)


def sample_targets(scenario: Scenario, count: int, rng: np.random.Generator) -> np.ndarray:
    """Random targets for `Planner.plan`: y halfway, x and y at the end."""
    y = scenario.max_lateral_position
    return rng.uniform([-y, TARGET_X[0], -y], [y, TARGET_X[1], y], (count, 3))


def smooth_disturbances(
    scenario: Scenario, count: int, cost: float, rng: np.random.Generator
) -> np.ndarray:
    """Slowly varying disturbances of shape (count, T + 1, 2 N), all with the given cost J.

    White noise averages out. These model drivers who keep accelerating, braking or drifting, which
    is what makes a collision likely at a given J.
    """
    phase = np.pi * np.arange(scenario.steps + 1) / scenario.steps
    modes = np.cos(np.arange(4)[:, None] * phase)  # (modes, T + 1)
    channels = NU * scenario.n_traffic
    # The cubes concentrate most disturbances on a few channels.
    weights = rng.normal(size=(count, 1, channels)) ** 3
    w = np.einsum("smc,mk->skc", weights * rng.normal(size=(count, 4, channels)), modes)
    w *= np.sqrt(disturbance_variance(scenario))
    return w * np.sqrt(cost / disturbance_cost(w, scenario))[:, None, None]


def refine(states, factor: int) -> np.ndarray:
    """Interpolate trajectories (samples, T + 1, vehicles, 4) linearly between the time steps."""
    states = np.asarray(states)
    s = np.arange(factor)[:, None, None] / factor
    start, end = states[:, :-1, None], states[:, 1:, None]
    fine = (start + s * (end - start)).reshape(len(states), -1, *states.shape[2:])
    return np.concatenate([fine, states[:, -1:]], axis=1)


@dataclass(frozen=True)
class DriveResult:
    """Outcome for every disturbance sample."""

    at_steps: np.ndarray  # collision at a time step, as covered by the contract
    anytime: np.ndarray  # collision at or between time steps
    regular: np.ndarray  # traffic kept the limits of the falsification up to the collision


def drive(scenario: Scenario, plan: Plan, disturbances, factor: int = 8) -> DriveResult:
    """Drive one plan through traffic with the given disturbances."""
    initial = np.concatenate([plan.states[0], *scenario.traffic_initial])
    states = simulate(scenario, disturbances, plan.inputs, initial).states
    fine = first_collision(refine(states, factor), scenario)
    first = np.where(fine >= 0, fine, factor * scenario.steps).min(axis=1)

    limits = [scenario.max_lateral_position, scenario.heading_limit, scenario.speed_limit]
    kept = np.all(np.abs(states[:, :, 1:, 1:]) <= limits, axis=(2, 3))
    after = np.arange(scenario.steps + 1) * factor > first[:, None]
    return DriveResult(
        at_steps=(first_collision(states, scenario) >= 0).any(axis=1),
        anytime=(fine >= 0).any(axis=1),
        regular=(kept | after).all(axis=1),
    )
