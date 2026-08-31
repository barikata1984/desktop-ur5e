from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from scipy.optimize import Bounds, LinearConstraint


@dataclass(frozen=True)
class DecisionTransform:
    """Diagonal mapping between physical coefficients x and solver coordinates z.

    The optimizer-facing convention is ``x = scale * z``.  Trajectory evaluation,
    diagnostics, journals, and result files stay in physical units.
    """

    scale: np.ndarray

    def __post_init__(self) -> None:
        scale = np.asarray(self.scale, dtype=np.float64)
        if scale.ndim != 1 or scale.size == 0:
            raise ValueError("decision scale must be a non-empty one-dimensional array")
        if not np.all(np.isfinite(scale)) or np.any(scale <= 0.0):
            raise ValueError("decision scale entries must be finite and > 0")
        object.__setattr__(self, "scale", scale.copy())

    @classmethod
    def identity(cls, size: int) -> DecisionTransform:
        if size < 1:
            raise ValueError("decision size must be >= 1")
        return cls(np.ones(size, dtype=np.float64))

    @classmethod
    def from_joint_scales(
        cls, joint_scales: np.ndarray | tuple[float, ...], num_harmonics: int
    ) -> DecisionTransform:
        joint_scales = np.asarray(joint_scales, dtype=np.float64)
        if joint_scales.ndim != 1:
            raise ValueError("joint decision scales must be one-dimensional")
        if num_harmonics < 1:
            raise ValueError("num_harmonics must be >= 1")
        coefficient_scales = np.repeat(joint_scales, num_harmonics)
        return cls(np.concatenate([coefficient_scales, coefficient_scales]))

    def to_physical(self, z: np.ndarray) -> np.ndarray:
        z = np.asarray(z, dtype=np.float64)
        self._validate_size(z)
        return self.scale * z

    def to_solver(self, x: np.ndarray) -> np.ndarray:
        x = np.asarray(x, dtype=np.float64)
        self._validate_size(x)
        return x / self.scale

    def bounds_to_solver(self, bounds: Bounds | None) -> Bounds | None:
        if bounds is None:
            return None
        return Bounds(
            np.asarray(bounds.lb, dtype=np.float64) / self.scale,
            np.asarray(bounds.ub, dtype=np.float64) / self.scale,
            keep_feasible=bounds.keep_feasible,
        )

    def constraint_to_solver(self, constraint: dict | LinearConstraint) -> dict | LinearConstraint:
        if isinstance(constraint, LinearConstraint):
            transformed = LinearConstraint(
                np.asarray(constraint.A, dtype=np.float64) * self.scale[None, :],
                constraint.lb,
                constraint.ub,
                keep_feasible=constraint.keep_feasible,
            )
            if hasattr(constraint, "name"):
                transformed.name = constraint.name
            return transformed

        transformed = dict(constraint)
        physical_fun: Callable[[np.ndarray], np.ndarray | float] = constraint["fun"]
        transformed["fun"] = lambda z, fun=physical_fun: fun(self.to_physical(z))
        physical_jac = constraint.get("jac")
        if callable(physical_jac):
            transformed["jac"] = lambda z, jac=physical_jac: (
                np.asarray(jac(self.to_physical(z)), dtype=np.float64) * self.scale
            )
        return transformed

    def constraints_to_solver(
        self, constraints: list[dict | LinearConstraint]
    ) -> list[dict | LinearConstraint]:
        return [self.constraint_to_solver(constraint) for constraint in constraints]

    def _validate_size(self, values: np.ndarray) -> None:
        if values.shape != self.scale.shape:
            raise ValueError(
                f"decision vector must have shape {self.scale.shape}, got {values.shape}"
            )
