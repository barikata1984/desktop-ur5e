"""Calibrate one TCP delay on three recordings and evaluate a fourth holdout."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from ur5e_sim.identification.persistence import atomic_write_json
from ur5e_sim.identification.tracking_calibration import calibrate_tcp_tracking


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording-root", type=Path, default=Path("scale_dependency"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    recordings = sorted(args.recording_root.glob("replay_recording_*/recording.npz"))
    if len(recordings) != 4:
        raise ValueError(f"expected exactly four recordings, found {len(recordings)}")
    report = calibrate_tcp_tracking(recordings[:3], recordings[3])
    atomic_write_json(args.output, report)
    print(json.dumps(report, indent=2))
    print(f"Output: {args.output}")


if __name__ == "__main__":
    main()
