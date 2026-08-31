from __future__ import annotations

import numpy as np
import pytest
from scipy.optimize import Bounds, LinearConstraint

from ur5e_sim.identification.constraints import JointLimits, _TrajectoryCache
from ur5e_sim.identification.decision_transform import DecisionTransform
from ur5e_sim.identification.optimizer import OptimizerConfig


def test_decision_transform_roundtrip_and_bounds() -> None:
    transform = DecisionTransform.from_joint_scales((np.pi, 2.0), num_harmonics=2)
    x = np.arange(1.0, 9.0)
    z = transform.to_solver(x)
    np.testing.assert_allclose(transform.to_physical(z), x)

    bounds = transform.bounds_to_solver(Bounds(-x, x))
    assert bounds is not None
    np.testing.assert_allclose(bounds.lb, -z)
    np.testing.assert_allclose(bounds.ub, z)


def test_decision_transform_preserves_linear_and_nonlinear_constraints() -> None:
    transform = DecisionTransform(np.array([np.pi, 2.0]))
    x = np.array([0.4, -0.3])
    z = transform.to_solver(x)

    linear = LinearConstraint(np.array([[1.0, -2.0]]), [-1.0], [2.0])
    linear.name = "linear"
    transformed_linear = transform.constraint_to_solver(linear)
    assert isinstance(transformed_linear, LinearConstraint)
    np.testing.assert_allclose(transformed_linear.A @ z, linear.A @ x)
    assert transformed_linear.name == "linear"

    nonlinear = {
        "type": "ineq",
        "name": "nonlinear",
        "fun": lambda value: np.array([value[0] ** 2 + value[1]]),
        "jac": lambda value: np.array([[2.0 * value[0], 1.0]]),
    }
    transformed_nonlinear = transform.constraint_to_solver(nonlinear)
    np.testing.assert_allclose(transformed_nonlinear["fun"](z), nonlinear["fun"](x))
    expected_jacobian = nonlinear["jac"](x) * transform.scale
    np.testing.assert_allclose(transformed_nonlinear["jac"](z), expected_jacobian)


def test_campaign_joint_limit_scale_is_applied_only_to_solver_limits() -> None:
    nominal = JointLimits(
        q_min=np.full(6, -np.pi),
        q_max=np.full(6, np.pi),
        dq_max=np.full(6, 2.0 * np.pi),
        ddq_max=np.full(6, 4.0 * np.pi),
    )
    config = OptimizerConfig(joint_limits=nominal, joint_limit_scale=0.99)
    solver = config.solver_joint_limits()
    np.testing.assert_allclose(solver.q_min, -0.99 * np.pi)
    np.testing.assert_allclose(solver.q_max, 0.99 * np.pi)
    np.testing.assert_allclose(solver.dq_max, 0.99 * 2.0 * np.pi)
    np.testing.assert_allclose(solver.ddq_max, 0.99 * 4.0 * np.pi)
    np.testing.assert_allclose(config.joint_limits.q_max, np.pi)


def test_windowed_fourier_campaign_endpoints_are_q0_and_stationary() -> None:
    q0 = np.linspace(-0.5, 0.5, 6)
    cache = _TrajectoryCache(6, 5, 0.2, 5.0, 100.0, q0)
    sample = cache.get(np.random.default_rng(42).normal(size=60))
    np.testing.assert_allclose(sample.position[[0, -1]], np.stack([q0, q0]), atol=1e-12)
    np.testing.assert_allclose(sample.velocity[[0, -1]], 0.0, atol=1e-12)
    np.testing.assert_allclose(sample.acceleration[[0, -1]], 0.0, atol=1e-12)


def test_optimizer_rejects_invalid_decision_or_joint_limit_scale() -> None:
    with pytest.raises(ValueError, match="decision_scale"):
        OptimizerConfig(decision_scale=(np.pi,))
    with pytest.raises(ValueError, match="joint_limit_scale"):
        OptimizerConfig(joint_limit_scale=1.01)
