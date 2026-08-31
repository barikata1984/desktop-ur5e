"""Warm-restart an interrupted raw D-opt campaign from accepted checkpoints."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from ur5e_sim.identification.campaign import RawDOptCampaignConfig, prepare_campaign


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign-dir", type=Path, required=True)
    parser.add_argument("--max-iterations", type=int, required=True)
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
        help="Must match the saved per-worker native thread limit.",
    )
    parser.add_argument("--allow-dirty", action="store_true")
    parser.add_argument("--status-only", action="store_true")
    return parser.parse_args()


def _status(campaign_dir: Path, requested_iterations: int) -> None:
    manifest_path = campaign_dir / "campaign_manifest.json"
    if not manifest_path.exists():
        raise FileNotFoundError(f"campaign manifest not found: {manifest_path}")
    campaign = json.loads(manifest_path.read_text())
    completed = 0
    interrupted = 0
    segment_count = 0
    cumulative_iterations = 0
    for run in campaign["runs"]:
        restart_root = Path(run["run_dir"]) / "restarts"
        for restart_index in range(run["restart_count"]):
            root = restart_root / f"restart_{restart_index:02d}"
            if (root / "restart_result.json").exists():
                completed += 1
            checkpoint_path = root / "checkpoint.json"
            if checkpoint_path.exists():
                checkpoint = json.loads(checkpoint_path.read_text())
                cumulative_iterations += int(checkpoint.get("cumulative_iteration", 0))
                segment_count += len(checkpoint.get("segments", []))
                if not checkpoint.get("restart_complete", False):
                    interrupted += 1
    total = campaign["total_solves"]
    print(
        f"completed={completed}/{total} interrupted={interrupted} "
        f"segments={segment_count} cumulative_iterations={cumulative_iterations} "
        f"requested_total_iterations_per_restart={requested_iterations} "
        f"remaining_budget={max(0, total * requested_iterations - cumulative_iterations)}"
    )


def main() -> None:
    args = parse_args()
    _status(args.campaign_dir, args.max_iterations)
    if args.status_only:
        return
    prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=args.campaign_dir,
            max_iterations=args.max_iterations,
            n_workers=args.n_workers,
            worker_thread_limit=args.worker_thread_limit,
            allow_dirty=args.allow_dirty,
        ),
        dry_run=False,
    )
    _status(args.campaign_dir, args.max_iterations)


if __name__ == "__main__":
    main()
