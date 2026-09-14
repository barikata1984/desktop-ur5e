from __future__ import annotations

import numpy as np

from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.execution import PlaybackConfig, TrajectoryPlayback
from ur5e_sim.identification.tracking_calibration import estimate_tcp_delay
from ur5e_sim.identification.validation import (
    _interval_acceleration,
    _payload_workspace_report,
)
from ur5e_sim.trajectories.base import TrajectorySample


def test_interval_acceleration_uses_recorded_velocity_difference() -> None:
    timestamp = np.array([0.0, 0.002, 0.005])
    velocity = np.array([[0.0, 1.0], [0.004, 0.994], [0.013, 0.991]])

    np.testing.assert_allclose(
        _interval_acceleration(velocity, timestamp),
        [[2.0, -3.0], [3.0, -1.0]],
    )


def test_payload_workspace_report_separates_clearance_and_constraint_residual() -> None:
    report = _payload_workspace_report(5.0e-9, 0.01)

    np.testing.assert_allclose(
        list(report.values()),
        [0.010000005, 0.01, 5.0e-9],
        rtol=0.0,
        atol=1e-15,
    )


def _servo_metrics(physics_timestep: float) -> tuple[np.ndarray, np.ndarray]:
    time = np.arange(0.0, 0.5 + 0.001, 0.002)
    frequency = 2.0 * np.pi / 0.5
    amplitude = np.array([0.01, 0.008, 0.006, 0.01, 0.008, 0.006])
    q0 = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    phase = frequency * time[:, None]
    trajectory = TrajectorySample(
        time=time,
        position=q0 + amplitude * (1.0 - np.cos(phase)),
        velocity=amplitude * frequency * np.sin(phase),
        acceleration=amplitude * frequency**2 * np.cos(phase),
    )
    model, data = build_ur5e_model(payload_xml="scenes/objects/payload_flat.xml")
    model.opt.timestep = physics_timestep
    arrays = TrajectoryPlayback(
        model,
        data,
        PlaybackConfig(use_pd_control=True, settle_time=0.2, wrench_source="analytic"),
    ).execute(trajectory).to_arrays()
    layout = DofLayout.from_model(model)
    velocity = arrays["dq"][:, layout.arm_dof]
    acceleration = _interval_acceleration(velocity, arrays["timestamp"])
    return np.max(np.abs(velocity), axis=0), np.max(np.abs(acceleration), axis=0)


def test_servo_velocity_and_interval_acceleration_converge_with_physics_substeps() -> None:
    velocity_02ms, acceleration_02ms = _servo_metrics(0.0002)
    velocity_01ms, acceleration_01ms = _servo_metrics(0.0001)

    np.testing.assert_allclose(velocity_02ms, velocity_01ms, rtol=0.01, atol=1e-4)
    np.testing.assert_allclose(acceleration_02ms, acceleration_01ms, rtol=0.01, atol=1e-3)


def test_tcp_delay_fit_recovers_synthetic_delay() -> None:
    reference_time = np.linspace(0.0, 1.0, 1001)
    reference_position = np.column_stack(
        [
            np.sin(2.0 * np.pi * reference_time),
            np.cos(3.0 * np.pi * reference_time),
            reference_time**2,
        ]
    )
    delay = 0.037
    observed_time = np.linspace(delay, 1.0, 800)
    observed_position = np.column_stack(
        [
            np.interp(observed_time - delay, reference_time, reference_position[:, axis])
            for axis in range(3)
        ]
    )

    fitted = estimate_tcp_delay(
        observed_time, observed_position, reference_time, reference_position
    )

    np.testing.assert_allclose(fitted["delay_s"], delay, atol=2e-5)
