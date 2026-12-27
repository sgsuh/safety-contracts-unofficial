"""Search for the most likely collision that respects a contract.

One nonlinear program is solved per traffic vehicle, candidate collision step and initial guess,
and the most likely solution is kept. Solutions are local optima, so failing to find a
counterexample does not prove safety. See docs/formulation.md, section 3.
"""

from collections.abc import Sequence
from concurrent.futures import Executor, ProcessPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from multiprocessing import get_context

import casadi as ca
import numpy as np

from safety_contracts.collision import ellipse_overlap_value
from safety_contracts.contract import Contract
from safety_contracts.geometry import footprints_overlap
from safety_contracts.models import NU, NX, joint_dynamics, traffic_controls
from safety_contracts.parameters import Scenario
from safety_contracts.simulation import (
    disturbance_cost,
    disturbance_variance,
    normalized_log_likelihood,
    simulate,
)

# The collision value must be below this bound, slightly under 1 so that solver tolerances cannot
# turn a touching pair into a miss.
COLLISION_BOUND = 0.98
# Weight that makes the ego inputs unique; negligible compared to the disturbance cost.
INPUT_WEIGHT = 1e-4
# Contract rows per time step are allocated in blocks of this size.
ROW_BLOCK = 8
# Candidate time steps of the collision.
COLLISION_STEPS = (15, 30, 45, 60)
# Initial guesses: ego maneuver and fraction of the distance covered.
GUESSES = tuple((m, r) for m in ("keep", "swerve", "change") for r in (0.5, 1.0))


@dataclass(frozen=True)
class Counterexample:
    """Collision trajectory. After `collision_step` the vehicles continue without disturbance."""

    vehicle: int  # index of the traffic vehicle, 1..N
    collision_step: int
    states: np.ndarray  # (T + 1, vehicles, 4)
    ego_inputs: np.ndarray  # (T + 1, 2)
    disturbances: np.ndarray  # (T + 1, 2 N)
    cost: float
    log_likelihood: float  # normalized, see simulation.normalized_log_likelihood


@dataclass(frozen=True)
class Attempt:
    """Outcome of one nonlinear program."""

    vehicle: int
    collision_step: int
    guess: tuple[str, float]
    status: str
    counterexample: Counterexample | None


def _overlap_function(scenario: Scenario) -> ca.Function:
    a, b = ca.SX.sym("a", NX), ca.SX.sym("b", NX)
    half_length, half_width = scenario.vehicle.length / 2, scenario.vehicle.width / 2
    value = ellipse_overlap_value(a[:2], a[2], b[:2], b[2], half_length, half_width)
    return ca.Function("overlap", [a, b], [value])


def _initial_guess(scenario: Scenario, vehicle: int, steps: int, maneuver: str, reach: float):
    """Undisturbed rollout in which the ego moves towards the vehicle.

    The driver model brakes for an ego vehicle in its lane, which creates poor local optima.
    Starting from maneuvers that leave the lane avoids them. `reach` is the fraction of the
    longitudinal distance to the vehicle that the ego covers.
    """
    zero = np.zeros((scenario.steps + 1, NU * scenario.n_traffic))
    path = simulate(scenario, zero).states[0]
    duration = steps * scenario.dt
    distance = reach * (path[steps, vehicle, 0] - path[steps, 0, 0])
    accel = np.clip(
        2 * distance / duration**2, scenario.ego_input_lower[1], scenario.ego_input_upper[1]
    )

    # Inputs that follow the lateral profile, from the flatness of the bicycle model.
    t = np.arange(scenario.steps + 1) * scenario.dt
    phase = np.clip(t / duration, 0, 1)
    shape = {
        "keep": 0 * t,
        "swerve": np.sin(np.pi * phase) ** 2,
        "change": phase**2 * (3 - 2 * phase),
    }
    vx = np.maximum(scenario.nominal_initial_state[3] + accel * t, 0.5)
    vy = np.gradient(scenario.road.lane_width * shape[maneuver], t)
    heading_rate = np.gradient(np.arctan2(vy, vx), t)
    steer = np.arctan(scenario.vehicle.wheelbase * heading_rate / np.hypot(vx, vy))
    u = np.column_stack([steer, np.full_like(t, accel)])
    u = np.clip(u, scenario.ego_input_lower, scenario.ego_input_upper)
    states = simulate(scenario, zero, u).states[0]
    return states[: steps + 1].reshape(steps + 1, -1).T, u[: steps + 1].T


def _complete(scenario: Scenario, x, u, w):
    """Extend a solution that ends at the collision to the full horizon, without disturbance."""
    missing = scenario.steps + 1 - x.shape[1]
    u_full = np.pad(u.T, ((0, missing), (0, 0)))
    w_full = np.pad(w.T, ((0, missing), (0, 0)))
    states = x.T.reshape(-1, scenario.n_traffic + 1, NX)
    if missing:
        rest = simulate(scenario, np.zeros_like(w_full), initial_state=x[:, -1]).states[0]
        states = np.concatenate([states, rest[1 : missing + 1]])
    return states, u_full, w_full


def verify(counterexample: Counterexample, scenario: Scenario, tolerance=0.05) -> bool:
    """Check a counterexample with the simulator and the exact rectangular footprints."""
    k, i = counterexample.collision_step, counterexample.vehicle
    simulated = simulate(
        scenario,
        counterexample.disturbances,
        counterexample.ego_inputs,
        counterexample.states[0].ravel(),
        saturate=False,
    ).states[0]
    error = np.abs(simulated[: k + 1] - counterexample.states[: k + 1]).max()
    overlap = footprints_overlap(simulated[k, 0], simulated[k, i], scenario.vehicle)
    return bool(error < tolerance and overlap)


@dataclass(frozen=True)
class _Problem:
    """Nonlinear program whose contract is a parameter, so that it can be reused."""

    opti: ca.Opti
    x: ca.MX
    u: ca.MX
    w: ca.MX
    normals: list[ca.MX]  # one (rows, 4) parameter per time step
    offsets: list[ca.MX]


# One entry per vehicle and default collision step. Each takes on the order of 100 MB, so outdated
# row counts must not be kept.
@lru_cache(maxsize=8)
def _build_problem(scenario: Scenario, vehicle: int, n: int, rows: int, max_iter: int) -> _Problem:
    """Set up the program for a collision at step n with up to `rows` half-spaces per step.

    Generating the derivatives takes longer than many solves, hence the cache.
    """
    h = scenario.dt
    f = joint_dynamics(scenario)
    nx, nw = f.size1_in(0), f.size1_in(2)
    x_sym = ca.SX.sym("x", nx)
    nominal = ca.Function("nominal", [x_sym], [traffic_controls(x_sym, scenario)])

    opti = ca.Opti()
    x = opti.variable(nx, n + 1)
    u = opti.variable(NU, n + 1)
    # Scaled to unit variance, which also makes the cost a plain sum of squares.
    w_unit = opti.variable(nw, n + 1)
    w = ca.diag(np.sqrt(disturbance_variance(scenario))) @ w_unit

    # Hermite-Simpson collocation.
    rate = f.map(n + 1)(x, u, w)
    x0, x1, f0, f1 = x[:, :-1], x[:, 1:], rate[:, :-1], rate[:, 1:]
    middle = f.map(n)(
        (x0 + x1) / 2 + h / 8 * (f0 - f1), (u[:, :-1] + u[:, 1:]) / 2, (w[:, :-1] + w[:, 1:]) / 2
    )
    opti.subject_to(ca.vec(x1 - x0 - h / 6 * (f0 + 4 * middle + f1)) == 0)

    # Initial conditions.
    lower, upper = scenario.ego_initial.lower, scenario.ego_initial.upper
    for j in range(NX):
        if lower[j] == upper[j]:
            opti.subject_to(x[j, 0] == lower[j])
        else:
            opti.subject_to(opti.bounded(lower[j], x[j, 0], upper[j]))
    opti.subject_to(x[NX:, 0] == np.concatenate(scenario.traffic_initial))

    # State and input limits.
    for i in range(scenario.n_traffic + 1):
        y, heading, speed = (x[NX * i + j, 1:] for j in (1, 2, 3))
        y_max = scenario.max_lateral_position
        opti.subject_to(opti.bounded(-y_max, y, y_max))
        opti.subject_to(opti.bounded(-scenario.heading_limit, heading, scenario.heading_limit))
        opti.subject_to(opti.bounded(0, speed, scenario.speed_limit))
    for j in range(NU):
        opti.subject_to(
            opti.bounded(scenario.ego_input_lower[j], u[j, :], scenario.ego_input_upper[j])
        )
    steering = (nominal.map(n + 1)(x) + w)[::NU, :]
    limit = scenario.traffic_steer_limit
    opti.subject_to(opti.bounded(-limit, ca.vec(steering), limit))

    normals = [opti.parameter(rows, NX) for _ in range(n + 1)]
    offsets = [opti.parameter(rows) for _ in range(n + 1)]
    for k in range(n + 1):
        opti.subject_to(normals[k] @ x[:NX, k] <= offsets[k])

    overlap = _overlap_function(scenario)(x[:NX, n], x[NX * vehicle : NX * (vehicle + 1), n])
    opti.subject_to(overlap <= COLLISION_BOUND)

    opti.minimize(ca.sumsqr(w_unit) + INPUT_WEIGHT * ca.sumsqr(u))
    opti.solver(
        "ipopt",
        {"expand": True, "print_time": False},
        {"print_level": 0, "sb": "yes", "max_iter": max_iter},
    )
    return _Problem(opti, x, u, w, normals, offsets)


def solve_collision(
    scenario: Scenario,
    contract: Contract,
    vehicle: int,
    collision_step: int,
    guess: tuple[str, float] = GUESSES[0],
    max_iter: int = 500,
) -> Attempt:
    """Find a locally most likely collision with one vehicle at one time step."""
    n = collision_step
    # Pad the contract with rows 0 <= 1. Rounding up the row count limits rebuilds.
    most = max(len(b) for b in contract.offsets[: n + 1])
    rows = ROW_BLOCK * max(1, -(-most // ROW_BLOCK))
    problem = _build_problem(scenario, vehicle, n, rows, max_iter)
    opti, x, u, w = problem.opti, problem.x, problem.u, problem.w
    for k in range(n + 1):
        missing = rows - len(contract.offsets[k])
        opti.set_value(problem.normals[k], np.pad(contract.normals[k], ((0, missing), (0, 0))))
        opti.set_value(
            problem.offsets[k], np.pad(contract.offsets[k], (0, missing), constant_values=1.0)
        )
    x_guess, u_guess = _initial_guess(scenario, vehicle, n, *guess)
    opti.set_initial(x, x_guess)
    opti.set_initial(u, u_guess)
    try:
        solution = opti.solve()
    except RuntimeError:
        # Raises again if the solver never ran, so that setup errors are not hidden.
        return Attempt(vehicle, n, guess, opti.stats()["return_status"], None)
    status = opti.stats()["return_status"]

    states, u_full, w_full = _complete(
        scenario, *(np.asarray(solution.value(v)).reshape(v.shape) for v in (x, u, w))
    )
    result = Counterexample(
        vehicle=vehicle,
        collision_step=n,
        states=states,
        ego_inputs=u_full,
        disturbances=w_full,
        cost=float(disturbance_cost(w_full, scenario)),
        log_likelihood=float(normalized_log_likelihood(w_full, scenario)),
    )
    if not verify(result, scenario):
        return Attempt(vehicle, n, guess, "Rejected_By_Simulation", None)
    return Attempt(vehicle, n, guess, status, result)


def make_pool(workers: int = 8) -> ProcessPoolExecutor:
    """Worker processes for `find_counterexample`, which take about 1 GB of memory each.

    Forking a threaded process could deadlock, hence the forkserver.
    """
    return ProcessPoolExecutor(workers, mp_context=get_context("forkserver"))


def find_counterexample(
    scenario: Scenario,
    contract: Contract,
    collision_steps: Sequence[int] = COLLISION_STEPS,
    pool: Executor | None = None,
) -> tuple[Counterexample | None, list[Attempt]]:
    """Return the most likely counterexample found, and the outcome of every attempt.

    A process pool can be passed in to avoid starting a new one for every call.
    """
    if pool is None:
        with make_pool() as new_pool:
            return find_counterexample(scenario, contract, collision_steps, new_pool)
    futures = [
        pool.submit(solve_collision, scenario, contract, i, k, guess)
        for i in range(1, scenario.n_traffic + 1)
        for k in collision_steps
        for guess in GUESSES
    ]
    attempts = [future.result() for future in futures]
    found = [a.counterexample for a in attempts if a.counterexample is not None]
    return min(found, key=lambda c: c.cost, default=None), attempts
