"""Smooth collision condition between two oriented vehicles.

This is the corrected form of Lemma 1 in the paper; see docs/formulation.md, section 5.
"""

import casadi as ca


def _scaled_rotation(theta, half_length, half_width):
    c, s = ca.cos(theta), ca.sin(theta)
    return ca.blockcat([[c * half_length, -s * half_width], [s * half_length, c * half_width]])


def ellipse_overlap_value(z0, theta0, z1, theta1, half_length, half_width):
    """Return a value that is <= 1 only if the inscribed ellipses of both vehicles overlap.

    The condition is sufficient but not necessary: values slightly above 1 may still
    correspond to a collision. Arguments may be numeric or CasADi symbolic.
    """
    c0 = _scaled_rotation(theta0, half_length, half_width)
    c1 = _scaled_rotation(theta1, half_length, half_width)
    z = ca.solve(c0, z1 - z0)
    m = ca.solve(c0, c1)

    # Rotation factor of the polar decomposition of m. The norm is never zero as det(m) > 0.
    cos_part = m[0, 0] + m[1, 1]
    sin_part = m[1, 0] - m[0, 1]
    norm = ca.sqrt(cos_part**2 + sin_part**2)
    q = ca.blockcat([[cos_part, -sin_part], [sin_part, cos_part]]) / norm

    return ca.sumsqr(ca.solve(m + q, z))
