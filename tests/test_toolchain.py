"""Feasibility check of CasADi and IPOPT as a replacement for Drake and SNOPT."""

import casadi as ca
import numpy as np

from helpers import HALF_LENGTH, HALF_WIDTH, VEHICLE, footprint
from safety_contracts.collision import ellipse_overlap_value
from safety_contracts.models import bicycle


def test_ipopt_finds_dynamically_consistent_collision():
    """The ego is too weak to reach the lead car, so the lead car must be disturbed."""
    steps, h = 60, 0.08
    sigma = np.array([0.1, 0.1])
    x_sym, v_sym = ca.SX.sym("x", 8), ca.SX.sym("v", 4)
    f = ca.Function(
        "f",
        [x_sym, v_sym],
        [
            ca.vertcat(
                bicycle(x_sym[:4], v_sym[:2], VEHICLE), bicycle(x_sym[4:], v_sym[2:], VEHICLE)
            )
        ],
    )

    opti = ca.Opti()
    x, u, w = opti.variable(8, steps + 1), opti.variable(2, steps + 1), opti.variable(2, steps + 1)
    v = ca.vertcat(u, w)
    for k in range(steps):
        f0, f1 = f(x[:, k], v[:, k]), f(x[:, k + 1], v[:, k + 1])
        mid = f((x[:, k] + x[:, k + 1]) / 2 + h / 8 * (f0 - f1), (v[:, k] + v[:, k + 1]) / 2)
        opti.subject_to(x[:, k + 1] - x[:, k] == h / 6 * (f0 + 4 * mid + f1))
    start = np.array([25.0, 1.75, 0, 10, 43.0, 1.75, 0, 10])
    opti.subject_to(x[:, 0] == start)
    opti.subject_to(opti.bounded(-0.15, u[0, :], 0.15))
    opti.subject_to(opti.bounded(-1, u[1, :], 1))
    opti.subject_to(
        ellipse_overlap_value(
            x[:2, steps], x[2, steps], x[4:6, steps], x[6, steps], HALF_LENGTH, HALF_WIDTH
        )
        <= 1
    )
    opti.minimize(ca.sum2(ca.sum1(w**2 / sigma)))
    times = np.arange(steps + 1) * h
    guess = np.tile(start[:, None], steps + 1)
    guess[[0, 4]] += 10 * times
    opti.set_initial(x, guess)
    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "sb": "yes", "max_iter": 500})
    solution = opti.solve()

    xs, vs = solution.value(x), solution.value(v)
    assert solution.value(opti.f) > 0.1

    # Re-simulate with a fine RK4 integrator and linearly interpolated inputs.
    state, substeps = start.copy(), 10
    dt = h / substeps
    for k in range(steps):
        for j in range(substeps):
            v0, vm, v1 = (
                vs[:, k] + (vs[:, k + 1] - vs[:, k]) * (j + s) / substeps for s in (0, 0.5, 1)
            )
            k1 = f(state, v0)
            k2 = f(state + dt / 2 * k1, vm)
            k3 = f(state + dt / 2 * k2, vm)
            k4 = f(state + dt * k3, v1)
            state = state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    state = np.asarray(state).ravel()
    np.testing.assert_allclose(state, xs[:, -1], atol=1e-3)

    # Allow for the solver tolerance on the active collision constraint.
    gap = footprint(state[:2], state[2]).distance(footprint(state[4:6], state[6]))
    assert gap < 1e-3
