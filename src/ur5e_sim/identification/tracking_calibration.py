from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from scipy.optimize import minimize_scalar


def _tracking_error(
    observed_time: np.ndarray,
    observed_position: np.ndarray,
    reference_time: np.ndarray,
    reference_position: np.ndarray,
    *,
    reference_shift_s: float,
) -> tuple[float, float, int]:
    query_time = observed_time + reference_shift_s
    mask = (query_time >= reference_time[0]) & (query_time <= reference_time[-1])
    if np.count_nonzero(mask) < 2:
        raise ValueError("recording and reference do not overlap")
    interpolated = np.column_stack(
        [
            np.interp(query_time[mask], reference_time, reference_position[:, axis])
            for axis in range(3)
        ]
    )
    error = np.linalg.norm(observed_position[mask] - interpolated, axis=1)
    return float(np.sqrt(np.mean(error**2))), float(np.max(error)), int(error.size)


def estimate_tcp_delay(
    observed_time: np.ndarray,
    observed_position: np.ndarray,
    reference_time: np.ndarray,
    reference_position: np.ndarray,
) -> dict[str, float | int]:
    """Fit one TCP delay by minimizing synchronized position RMS error."""
    result = minimize_scalar(
        lambda shift: _tracking_error(
            observed_time,
            observed_position,
            reference_time,
            reference_position,
            reference_shift_s=float(shift),
        )[0],
        bounds=(-0.1, 0.1),
        method="bounded",
        options={"xatol": 1e-8},
    )
    rms, maximum, count = _tracking_error(
        observed_time,
        observed_position,
        reference_time,
        reference_position,
        reference_shift_s=float(result.x),
    )
    return {
        "delay_s": float(-result.x),
        "rms_position_error_m": rms,
        "max_position_error_m": maximum,
        "sample_count": count,
    }


def _load_recording(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    with np.load(path, allow_pickle=False) as recording:
        observed_time = np.asarray(recording["time"], dtype=np.float64)
        observed_position = np.asarray(recording["tip_position"], dtype=np.float64)
        reference_time = np.asarray(recording["ref_time"], dtype=np.float64)
        reference_position = np.asarray(recording["ref_tip_position"], dtype=np.float64)
    finite = np.isfinite(reference_time) & np.all(np.isfinite(reference_position), axis=1)
    return observed_time, observed_position, reference_time[finite], reference_position[finite]


def calibrate_tcp_tracking(
    calibration_paths: list[Path], holdout_path: Path
) -> dict[str, Any]:
    """Fit a fixed TCP delay on calibration recordings and score one holdout."""
    if not calibration_paths:
        raise ValueError("at least one calibration recording is required")
    calibration = []
    for path in calibration_paths:
        values = _load_recording(path)
        calibration.append({"recording": str(path), **estimate_tcp_delay(*values)})

    fixed_delay = float(np.median([item["delay_s"] for item in calibration]))
    holdout_values = _load_recording(holdout_path)
    rms, maximum, count = _tracking_error(
        *holdout_values,
        reference_shift_s=-fixed_delay,
    )
    return {
        "calibration": calibration,
        "fixed_delay_s": fixed_delay,
        "holdout": {
            "recording": str(holdout_path),
            "rms_position_error_m": rms,
            "max_position_error_m": maximum,
            "sample_count": count,
        },
        "interpretation": "empirical_holdout_only_not_a_hardware_guarantee",
    }
