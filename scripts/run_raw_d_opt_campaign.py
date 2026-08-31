"""Generate or execute the fixed raw D-optimal UR5e campaign."""

from __future__ import annotations

import argparse
from pathlib import Path

from ur5e_sim.identification.campaign import RawDOptCampaignConfig, prepare_campaign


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
