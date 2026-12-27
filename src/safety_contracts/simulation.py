"""Disturbance sampling, likelihood and rollouts of the traffic system.

Inputs and disturbances are given at the time steps k = 0..T and interpolated linearly in
between, exactly as in the falsification problem.
"""

from dataclasses import dataclass
from functools import lru_cache

import casadi as ca
import numpy as np

from safety_contracts.geometry import footprints_overlap
from safety_contracts.models import NU, NX, joint_dynamics, traffic_controls
from safety_contracts.parameters import Scenario


@dataclass(frozen=True)
class Rollout:
    """Batch of simulated trajectories."""

    states: np.ndarray  # (samples, T + 1, vehicles, 4), vehicle 0 is the ego
    disturbances: np.ndarray  # (samples, T + 1, 2 N), as applied after steering saturation


def disturbance_variance(scenario: Scenario) -> np.ndarray:
    return np.tile(scenario.driver.disturbance_variance, scenario.n_traffic)


def sample_disturbances(scenario: Scenario, samples: int, rng: np.random.Generator) -> np.ndarray:
    """Draw independent Gaussian disturbances of shape (samples, T + 1, 2 N)."""
    std = np.sqrt(disturbance_variance(scenario))
    return rng.normal(size=(samples, scenario.steps + 1, len(std))) * std


def disturbance_cost(disturbances, scenario: Scenario) -> np.ndarray:
    """Falsification cost J, the sum of w' Sigma^-1 w over all time steps."""
    return np.sum(np.asarray(disturbances) ** 2 / disturbance_variance(scenario), axis=(-2, -1))


def normalized_log_likelihood(disturbances, scenario: Scenario) -> np.ndarray:
    """Log-likelihood without the |Sigma| term, as we read Fig. 4 of the paper."""
    n_values = (scenario.steps + 1) * NU * scenario.n_traffic
    return -n_values / 2 * np.log(2 * np.pi) - disturbance_cost(disturbances, scenario) / 2


@lru_cache(maxsize=16)
def step_function(scenario: Scenario, substeps: int = 4) -> ca.Function:
    """RK4 integration over one time step with linearly interpolated inputs."""
    f = joint_dynamics(scenario)
    x0 = ca.SX.sym("x0", f.size1_in(0))
    u0, u1 = ca.SX.sym("u0", f.size1_in(1)), ca.SX.sym("u1", f.size1_in(1))
    w0, w1 = ca.SX.sym("w0", f.size1_in(2)), ca.SX.sym("w1", f.size1_in(2))
    h = scenario.dt / substeps

    def rate(x, s):
        return f(x, u0 + s * (u1 - u0), w0 + s * (w1 - w0))

    x = x0
    for i in range(substeps):
        s0, s1 = i / substeps, (i + 1) / substeps
        mid = (s0 + s1) / 2
        k1 = rate(x, s0)
        k2 = rate(x + h / 2 * k1, mid)
        k3 = rate(x + h / 2 * k2, mid)
        k4 = rate(x + h * k3, s1)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return ca.Function("step", [x0, u0, u1, w0, w1], [x])


@lru_cache(maxsize=16)
def _nominal_controls(scenario: Scenario) -> ca.Function:
    x = ca.SX.sym("x", NX * (scenario.n_traffic + 1))
    return ca.Function("nominal", [x], [traffic_controls(x, scenario)])


def simulate(
    scenario: Scenario, disturbances, ego_inputs=None, initial_state=None, saturate=True
) -> Rollout:
    """Simulate the ego with open-loop inputs and the traffic with its reactive driver models.

    `disturbances` has shape (T + 1, 2 N) or (samples, T + 1, 2 N) and `ego_inputs` has shape
    (T + 1, 2). Steering disturbances are reduced so that the total traffic steering stays within
    about `scenario.traffic_steer_limit`, and speeds are clipped at zero.
    With `saturate=False` the disturbances are applied exactly as given.
    """
    n_steps = scenario.steps + 1
    w = np.array(disturbances, dtype=float)
    w = w.reshape(-1, n_steps, NU * scenario.n_traffic)
    u = np.zeros((n_steps, NU)) if ego_inputs is None else np.asarray(ego_inputs, dtype=float)
    if u.shape != (n_steps, NU):
        raise ValueError(f"ego_inputs must have shape {(n_steps, NU)}, got {u.shape}")
    x0 = scenario.nominal_initial_state if initial_state is None else np.asarray(initial_state)

    nominal = _nominal_controls(scenario)
    step = step_function(scenario)
    limit = scenario.traffic_steer_limit

    def limit_steering(x, w_k):
        if not saturate:
            return
        steer = np.asarray(nominal(x.T)).T[:, ::NU]
        w_k[:, ::NU] = np.clip(steer + w_k[:, ::NU], -limit, limit) - steer

    states = np.empty((len(w), n_steps, len(x0)))
    states[:, 0] = x0
    limit_steering(states[:, 0], w[:, 0])
    for k in range(scenario.steps):
        x = states[:, k]
        # Saturate the next disturbance with the current driver steering, which changes slowly.
        w_next = w[:, k + 1].copy()
        limit_steering(x, w_next)
        inputs = (np.tile(u[j][:, None], len(w)) for j in (k, k + 1))
        x_next = np.asarray(step(x.T, *inputs, w[:, k].T, w_next.T)).T
        x_next[:, NX - 1 :: NX] = np.maximum(x_next[:, NX - 1 :: NX], 0)
        states[:, k + 1] = x_next
        w[:, k + 1] = w_next
    return Rollout(states.reshape(len(w), n_steps, -1, NX), w)


def first_collision(states, scenario: Scenario) -> np.ndarray:
    """First step at which the ego overlaps each traffic vehicle, or -1.

    `states` has shape (samples, T + 1, vehicles, 4); the result has shape (samples, N).
    """
    overlap = footprints_overlap(states[:, :, :1], states[:, :, 1:], scenario.vehicle)
    return np.where(overlap.any(axis=1), overlap.argmax(axis=1), -1)
