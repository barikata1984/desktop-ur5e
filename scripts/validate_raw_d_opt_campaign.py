"""Gate, rank, and replay completed raw D-opt campaign candidates."""

from __future__ import annotations

import argparse
from pathlib import Path

from ur5e_sim.identification.validation import validate_campaign


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign-dir", type=Path, required=True)
    parser.add_argument("--publish-latest", action="store_true")
    args = parser.parse_args()
    summary = validate_campaign(args.campaign_dir, publish=args.publish_latest)
    for condition, report in summary["conditions"].items():
        selected = report["selected"]
        print(
            f"{condition}: passed={report['gate_pass_count']}/{report['candidate_count']} "
            f"selected={selected['result_path'] if selected else 'none'}"
        )


if __name__ == "__main__":
    main()
