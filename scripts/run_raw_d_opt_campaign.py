"""Generate or execute the fixed raw D-optimal UR5e campaign."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from ur5e_sim.identification.campaign import RawDOptCampaignConfig, prepare_campaign


def _parse_ee_condition(value: str) -> tuple[str, float | None]:
    name, separator, raw_limit = value.partition("=")
    if not separator or not name or not raw_limit:
        raise argparse.ArgumentTypeError("EE condition must use NAME=LIMIT syntax")
    if raw_limit.lower() in {"none", "unlimited"}:
        return name, None
    try:
        limit = float(raw_limit)
    except ValueError as error:
        raise argparse.ArgumentTypeError(
            "EE condition limit must be a number or unlimited"
        ) from error
    if limit <= 0.0:
        raise argparse.ArgumentTypeError("EE condition limit must be positive")
    return name, limit


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--max-iterations", type=int, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--n-workers",
        type=int,
        default=1,
        help="Campaign-wide maximum number of concurrent restart processes.",
    )
    parser.add_argument(
        "--worker-thread-limit",
        type=int,
        default=1,
        help="Maximum native math-library threads used by each restart worker.",
    )
    parser.add_argument(
        "--q-max",
        type=float,
        default=math.pi,
        help="Symmetric absolute joint-position limit in rad (default: pi).",
    )
    parser.add_argument(
        "--dq-max",
        type=float,
        default=2.0 * math.pi,
        help="Absolute joint-velocity limit in rad/s (default: 2*pi).",
    )
    parser.add_argument(
        "--ddq-max",
        type=float,
        default=4.0 * math.pi,
        help="Absolute joint-acceleration limit in rad/s^2 (default: 4*pi).",
    )
    parser.add_argument(
        "--payload-workspace-safety-margin",
        type=float,
        default=0.01,
        help="Required payload clearance from workspace bounds in metres (default: 0.01).",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=5.0,
        help="Trajectory duration in seconds (default: 5.0).",
    )
    parser.add_argument(
        "--base-freq",
        type=float,
        default=0.2,
        help="Fundamental Fourier frequency in Hz (default: 0.2).",
    )
    parser.add_argument(
        "--ee-condition",
        action="append",
        type=_parse_ee_condition,
        metavar="NAME=LIMIT",
        help=(
            "Run only the named EE velocity conditions. Repeat for multiple conditions; "
            "LIMIT accepts a positive m/s value or 'unlimited'. The fixed 0.25/unlimited "
            "campaign is used when omitted."
        ),
    )
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument(
        "--allow-dirty",
        action="store_true",
        help="Permit a dirty worktree for smoke tests; never use for the full campaign.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    campaign = RawDOptCampaignConfig(
        output_dir=args.output_dir,
        max_iterations=args.max_iterations,
        n_workers=args.n_workers,
        worker_thread_limit=args.worker_thread_limit,
        **({"ee_conditions": tuple(args.ee_condition)} if args.ee_condition else {}),
        q_max=args.q_max,
        dq_max=args.dq_max,
        ddq_max=args.ddq_max,
        payload_workspace_safety_margin=args.payload_workspace_safety_margin,
        duration=args.duration,
        base_freq=args.base_freq,
        allow_dirty=args.allow_dirty,
    )
    runs = prepare_campaign(campaign, dry_run=args.dry_run)
    print(f"Prepared {len(runs)} runs / {sum(run['restart_count'] for run in runs)} solves")
    print(f"Campaign-wide worker limit: {args.n_workers}")
    print(f"Per-worker native thread limit: {args.worker_thread_limit}")
    print(f"Output: {args.output_dir}")
    if args.dry_run:
        print("Dry run only; no optimizer was started.")


if __name__ == "__main__":
    main()
