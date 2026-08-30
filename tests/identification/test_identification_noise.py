import numpy as np

from ur5e_sim.core.layout import DofLayout
from ur5e_sim.identification.noise import (
    EMPIRICAL_NOISE_PROFILE,
    EmpiricalMeasurementNoise,
)

from .conftest import load_identification_scene


def test_empirical_profile_uses_moment_first_wrench_order() -> None:
    profile = EMPIRICAL_NOISE_PROFILE
    np.testing.assert_allclose(
        profile.wrench_std,
        [0.0033795473, 0.0030214647, 0.0009894570, 0.0668342223, 0.0830714902, 0.0654419270],
    )
    np.testing.assert_array_equal(profile.wrench_quantization, [0.001] * 3 + [0.01] * 3)
    np.testing.assert_array_equal(profile.joint_position_std, [1.5e-5] * 6)


def test_empirical_wrench_process_reproduces_calibrated_statistics() -> None:
    loaded = load_identification_scene()
    process = EmpiricalMeasurementNoise(
        DofLayout.from_model(loaded.model), np.random.default_rng(123), EMPIRICAL_NOISE_PROFILE
    )
    samples = np.asarray(
        [process.observe_wrench(index / 60.0, np.zeros(6)) for index in range(20_000)]
    )

    quantization = np.asarray(EMPIRICAL_NOISE_PROFILE.wrench_quantization)
    np.testing.assert_allclose(samples / quantization, np.round(samples / quantization), atol=1e-10)
    np.testing.assert_allclose(samples.std(axis=0), EMPIRICAL_NOISE_PROFILE.wrench_std, rtol=0.12)

    lag1 = np.array([np.corrcoef(samples[:-1, axis], samples[1:, axis])[0, 1] for axis in range(6)])
    np.testing.assert_allclose(lag1, EMPIRICAL_NOISE_PROFILE.wrench_lag1, atol=0.06)
    np.testing.assert_allclose(
        np.corrcoef(samples, rowvar=False),
        EMPIRICAL_NOISE_PROFILE.wrench_correlation,
        atol=0.08,
    )


def test_empirical_joint_velocity_and_acceleration_come_from_one_position_series() -> None:
    loaded = load_identification_scene()
    process = EmpiricalMeasurementNoise(
        DofLayout.from_model(loaded.model), np.random.default_rng(456), EMPIRICAL_NOISE_PROFILE
    )
    samples = []
    for index in range(12_000):
        q, dq, ddq = process.observe_joint_state(
            index * 0.002,
            np.zeros(loaded.model.nq),
            np.zeros(loaded.model.nv),
            np.zeros(loaded.model.nv),
        )
        samples.append((q[:6], dq[:6], ddq[:6]))
    samples = np.asarray(samples)[2_000:]

    np.testing.assert_allclose(samples[:, 0].std(axis=0), 1.5e-5, rtol=0.05)
    np.testing.assert_allclose(samples[:, 1].std(axis=0), 6.24e-4, rtol=0.10)
    np.testing.assert_allclose(samples[:, 2].std(axis=0), 6.2e-3, rtol=0.15)
