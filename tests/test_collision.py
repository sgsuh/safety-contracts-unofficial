import casadi as ca
import numpy as np

from helpers import HALF_LENGTH, HALF_WIDTH, footprint, rotation
from safety_contracts.collision import ellipse_overlap_value

N_SAMPLES = 5000


def test_flagged_samples_are_real_collisions():
    rng = np.random.default_rng(0)
    theta0, theta1 = rng.uniform(-np.pi, np.pi, (2, N_SAMPLES))
    z = rng.uniform(-5.5, 5.5, (2, N_SAMPLES))

    args = [ca.SX.sym("z", 2), ca.SX.sym("t0"), ca.SX.sym("t1")]
    value = ellipse_overlap_value(
        ca.SX.zeros(2), args[1], args[0], args[2], HALF_LENGTH, HALF_WIDTH
    )
    flagged = (
        np.asarray(ca.Function("f", args, [value])(z, theta0[None], theta1[None])).ravel() <= 1
    )

    # Exact ellipse overlap through support functions of the Minkowski sum.
    phi = np.linspace(0, 2 * np.pi, 721)
    directions = np.stack([np.cos(phi), np.sin(phi)])
    scale = np.diag([HALF_LENGTH, HALF_WIDTH])
    exact = np.empty(N_SAMPLES, dtype=bool)
    for i in range(N_SAMPLES):
        support = sum(
            np.linalg.norm(scale @ rotation(t).T @ directions, axis=0)
            for t in (theta0[i], theta1[i])
        )
        exact[i] = np.all(z[:, i] @ directions <= support)

    assert flagged.sum() > 500
    assert not np.any(flagged & ~exact)
    assert np.sum(exact & ~flagged) < 0.1 * exact.sum()
    for i in np.flatnonzero(flagged):
        assert footprint(np.zeros(2), theta0[i]).intersects(footprint(z[:, i], theta1[i]))
