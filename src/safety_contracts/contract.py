"""Safety contracts: convex constraints on the ego state at every time step."""

from dataclasses import dataclass

import numpy as np

from safety_contracts.models import NX


@dataclass(frozen=True)
class Contract:
    """Half-spaces normals[k] @ x <= offsets[k] on the ego state for k = 0..T."""

    normals: tuple[np.ndarray, ...]  # each of shape (m_k, 4)
    offsets: tuple[np.ndarray, ...]  # each of shape (m_k,)

    @classmethod
    def unrestricted(cls, steps: int) -> "Contract":
        return cls((np.zeros((0, NX)),) * (steps + 1), (np.zeros(0),) * (steps + 1))

    @classmethod
    def from_dict(cls, data: dict) -> "Contract":
        """Read the `contract` entry of a stored synthesis result."""
        return cls(
            tuple(np.reshape(a, (-1, NX)).astype(float) for a in data["normals"]),
            tuple(np.asarray(b, dtype=float) for b in data["offsets"]),
        )

    def with_halfspace(self, k: int, normal, offset: float) -> "Contract":
        """Return a copy with one more half-space at step k."""
        normals, offsets = list(self.normals), list(self.offsets)
        normals[k] = np.vstack([normals[k], normal])
        offsets[k] = np.append(offsets[k], offset)
        return Contract(tuple(normals), tuple(offsets))

    def violation(self, ego_states) -> float:
        """Largest constraint violation of a path of shape (<= T + 1, 4); <= 0 if satisfied."""
        slacks = [
            a @ x - b for a, b, x in zip(self.normals, self.offsets, ego_states, strict=False)
        ]
        return float(np.concatenate([*slacks, [-np.inf]]).max())
