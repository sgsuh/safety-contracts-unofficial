"""Over-approximated reachable sets of the ego vehicle and contract updates.

Sets are polytopes {x : A x <= b} over (x, y, heading, speed) with a fixed set of face directions,
plus the faces of limits and contracts. For every direction, a linear upper bound of the dynamics
is integrated over one time step, so each computed set contains all reachable states. See
docs/formulation.md, section 6.
"""

from dataclasses import dataclass
from functools import cached_property

import numpy as np
import shapely
from scipy.optimize import linprog
from scipy.spatial import HalfspaceIntersection

from safety_contracts.contract import Contract
from safety_contracts.geometry import footprint_corners
from safety_contracts.models import NX
from safety_contracts.parameters import Box, Scenario, VehicleParams
from safety_contracts.rules import NO_RULES, RuleSet

# Sets with a smaller inscribed ball are treated as empty.
MIN_RADIUS = 1e-7
# Flat dimensions of the initial set are widened to this half-width.
MIN_HALF_WIDTH = 1e-3


def _template() -> np.ndarray:
    """Unit face directions: single states and the pairs that become correlated."""
    rows = [*np.eye(NX)]
    rows += [[1, 0, 0, s * t] for t in (0.5, 1.0, 2.0, 4.0) for s in (1, -1)]
    rows += [[0, 1, s * r, 0] for r in (3.0, 10.0, 30.0) for s in (1, -1)]
    rows += [[1, s * m, 0, 0] for m in (1.0, 3.0) for s in (1, -1)]
    rows = np.array(rows, dtype=float)
    rows /= np.linalg.norm(rows, axis=1, keepdims=True)
    return np.vstack([rows, -rows])


TEMPLATE = _template()


@dataclass(frozen=True)
class Polytope:
    """Bounded set {x : normals @ x <= offsets}."""

    normals: np.ndarray
    offsets: np.ndarray

    @classmethod
    def from_box(cls, lower, upper) -> "Polytope":
        identity = np.eye(len(lower))
        return cls(np.vstack([identity, -identity]), np.concatenate([upper, np.negative(lower)]))

    def intersect(self, normals, offsets) -> "Polytope":
        return Polytope(np.vstack([self.normals, normals]), np.append(self.offsets, offsets))

    def contains(self, points, tolerance=1e-7) -> np.ndarray:
        return np.all(np.asarray(points) @ self.normals.T <= self.offsets + tolerance, axis=-1)

    @cached_property
    def vertices(self) -> np.ndarray:
        """All vertices, or an array without rows if the set is empty."""
        dim = self.normals.shape[1]
        norms = np.linalg.norm(self.normals, axis=1, keepdims=True)
        # Center and radius of the largest inscribed ball.
        ball = linprog(
            np.append(np.zeros(dim), -1.0),
            A_ub=np.hstack([self.normals, norms]),
            b_ub=self.offsets,
            bounds=[(None, None)] * dim + [(None, 1.0)],
        )
        if ball.status == 2 or (ball.status == 0 and ball.x[-1] < MIN_RADIUS):
            return np.zeros((0, dim))
        if ball.status != 0:
            raise RuntimeError(f"Chebyshev center failed: {ball.message}")
        halfspaces = np.hstack([self.normals, -self.offsets[:, None]]) / norms
        return HalfspaceIntersection(halfspaces, ball.x[:-1]).intersections

    @property
    def is_empty(self) -> bool:
        return len(self.vertices) == 0

    def support(self, directions) -> np.ndarray:
        """Maximum of d @ x over the set for every row d."""
        return (np.asarray(directions) @ self.vertices.T).max(axis=1)

    def bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return self.vertices.min(axis=0), self.vertices.max(axis=0)

    def footprint(self) -> shapely.Geometry:
        """Projection on the (x, y) plane."""
        return shapely.MultiPoint(self.vertices[:, :2]).convex_hull


def state_limits(scenario: Scenario) -> Polytope:
    """Limits on y, heading and speed, the same as in the falsification problem."""
    y, heading = scenario.max_lateral_position, scenario.heading_limit
    box = Polytope.from_box([0, -y, -heading, 0], [0, y, heading, scenario.speed_limit])
    keep = [1, 2, 3, 5, 6, 7]  # x is not limited
    return Polytope(box.normals[keep], box.offsets[keep])


def initial_set(scenario: Scenario) -> Polytope:
    lower, upper = np.array(scenario.ego_initial.lower), np.array(scenario.ego_initial.upper)
    center = (lower + upper) / 2
    half = np.maximum((upper - lower) / 2, MIN_HALF_WIDTH)
    return Polytope.from_box(center - half, center + half)


def propagate(current: Polytope, scenario: Scenario) -> Polytope:
    """Over-approximate the states reachable after one time step for any admissible input."""
    h, vehicle = scenario.dt, scenario.vehicle
    (steer_lo, accel_lo), (steer_hi, accel_hi) = scenario.ego_input_lower, scenario.ego_input_upper
    lower, upper = current.bounds()

    # Bounds on speed, yaw rate and heading that hold during the whole step.
    v_lo, v_hi = lower[3] + min(accel_lo, 0) * h, upper[3] + max(accel_hi, 0) * h
    tan_max = np.tan(max(abs(steer_lo), abs(steer_hi)))
    yaw_rate = max(abs(v_lo), abs(v_hi)) * tan_max / vehicle.wheelbase
    th_lo, th_hi = lower[2] - yaw_rate * h, upper[2] + yaw_rate * h
    th_max = max(abs(th_lo), abs(th_hi))

    # sin(heading) = slope * heading + error, with |error| <= sin_error for |heading| <= th_max.
    slope = np.sin(th_max) / th_max
    peak = np.arccos(slope)
    sin_error = np.sin(peak) - slope * peak
    s_lo, s_hi = np.sin(th_lo), np.sin(th_hi)

    d = TEMPLATE
    dx, dy, dth, dv = d.T
    # dx * v * cos(heading) <= dx * cx * v + backward_slack
    cx = np.where(dx >= 0, 1.0, np.cos(th_max))
    backward_slack = np.abs(dx) * max(0.0, -v_lo) * (1 - np.cos(th_max))

    offsets = np.full(len(d), np.inf)
    # dy * v * sin(heading) <= dy * (p * sin(heading) + q * v - p * q), McCormick planes
    # with (p, q) from the corners of the speed and sine ranges.
    for upper_plane, lower_plane in (
        ((v_hi, s_lo), (v_lo, s_lo)),
        ((v_lo, s_hi), (v_hi, s_hi)),
    ):
        p = np.where(dy >= 0, upper_plane[0], lower_plane[0])
        q = np.where(dy >= 0, upper_plane[1], lower_plane[1])
        on_heading = dy * p * slope
        on_speed = dx * cx + dy * q
        constant = -dy * p * q + np.abs(dy * p) * sin_error + backward_slack

        # Contribution of the state at the start of the step.
        start = d.copy()
        start[:, 2] += h * on_heading
        start[:, 3] += h * on_speed
        # Yaw rate and acceleration at time s act with a gain that is linear in s. The largest
        # contribution is convex in the gain, so the trapezoidal rule is an upper bound.
        inputs = 0
        for gain_th, gain_v in (
            (dth + h * on_heading, dv + h * on_speed),
            (dth, dv),
        ):
            inputs = inputs + h / 2 * (
                yaw_rate * np.abs(gain_th) + np.maximum(accel_lo * gain_v, accel_hi * gain_v)
            )
        offsets = np.minimum(offsets, current.support(start) + h * constant + inputs)

    limits = state_limits(scenario)
    return Polytope(d, offsets).intersect(limits.normals, limits.offsets)


def obstacle(
    traffic_state, heading_range, vehicle: VehicleParams, extensions=(0.0, 0.0), samples=5
) -> shapely.Polygon:
    """Convex region of ego centers that contains every collision with one traffic vehicle.

    The ego may have any heading in `heading_range`. `extensions` lengthens the traffic vehicle
    along the road, towards its rear and its front.
    """
    headings = np.linspace(*heading_range, samples)
    # Between two samples a corner moves on an arc; a larger radius keeps it inside the hull.
    inflation = 1 / np.cos((headings[1] - headings[0]) / 2)
    ego = np.zeros((samples, NX))
    ego[:, 2] = headings
    ego_corners = footprint_corners(ego, vehicle).reshape(-1, 2) * inflation
    corners = footprint_corners(np.asarray(traffic_state), vehicle)
    rear, front = extensions
    corners = np.vstack([corners - [rear, 0], corners + [front, 0]])
    return shapely.MultiPoint((corners[:, None] - ego_corners).reshape(-1, 2)).convex_hull


def best_halfspace(region: shapely.Geometry, blocked: shapely.Polygon):
    """Face of `blocked` that separates it from the largest part of `region`.

    Returns (normal, offset, area) such that normal @ p <= offset excludes the blocked polygon.
    """
    ring = np.asarray(shapely.geometry.polygon.orient(blocked).exterior.coords)
    x_min, y_min, x_max, y_max = region.union(blocked).bounds
    reach = 2 * np.hypot(x_max - x_min, y_max - y_min)
    best = None
    for p, q in zip(ring[:-1], ring[1:], strict=True):
        tangent = (q - p) / np.linalg.norm(q - p)
        outward = np.array([tangent[1], -tangent[0]])
        allowed = shapely.Polygon(
            [
                p - reach * tangent,
                p + reach * tangent,
                p + reach * tangent + reach * outward,
                p - reach * tangent + reach * outward,
            ]
        )
        area = region.intersection(allowed).area
        if best is None or area > best[2]:
            best = (-outward, float(-outward @ p), area)
    return best


@dataclass(frozen=True)
class ReachResult:
    """Safe reachable sets for k = 0, 1, ... ending early with an empty set."""

    contract: Contract
    safe_sets: list[Polytope]

    @property
    def is_empty(self) -> bool:
        return self.safe_sets[-1].is_empty

    def reaches(self, goal: Box) -> bool:
        """Whether the final safe set intersects the goal; over-approximated."""
        if self.is_empty:
            return False
        box = Polytope.from_box(goal.lower, goal.upper)
        return not self.safe_sets[-1].intersect(box.normals, box.offsets).is_empty


def update_contract(
    scenario: Scenario, contract: Contract, traffic_states=None, rules: RuleSet = NO_RULES
) -> ReachResult:
    """Propagate the ego under a contract and extend it to avoid the given traffic states.

    `traffic_states` has shape (K + 1, N, 4) with K <= T. Later steps, and all steps if it is
    None, are propagated without new constraints. `rules` adds the required gaps to the traffic; the
    rules on the ego alone belong to the initial contract.
    """
    traffic_states = np.zeros((0, 0, NX)) if traffic_states is None else traffic_states
    safe_sets: list[Polytope] = []
    for k in range(scenario.steps + 1):
        reachable = propagate(safe_sets[-1], scenario) if k else initial_set(scenario)
        safe = reachable.intersect(contract.normals[k], contract.offsets[k])
        for state in traffic_states[k] if k < len(traffic_states) else ():
            if safe.is_empty:
                break
            lower, upper = safe.bounds()
            blocked = obstacle(
                state, (lower[2], upper[2]), scenario.vehicle, rules.extensions(upper[3])
            )
            region = safe.footprint()
            if region.intersection(blocked).area <= 0:
                continue
            normal, offset, _ = best_halfspace(region, blocked)
            contract = contract.with_halfspace(k, [*normal, 0, 0], offset)
            safe = safe.intersect([[*normal, 0, 0]], [offset])
        safe_sets.append(safe)
        if safe.is_empty:
            break
    return ReachResult(contract, safe_sets)
