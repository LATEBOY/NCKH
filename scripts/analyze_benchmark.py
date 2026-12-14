#!/usr/bin/env python3
"""Summarize per-pad landing benchmark CSV and compare against Stage A baseline."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path
from typing import Dict, List

BASELINE_ERR_XY = {
    1: 0.144,
    2: 0.059,
    3: 0.204,
    4: 0.157,
}


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze landing benchmark CSV.")
    parser.add_argument(
        "--csv",
        type=Path,
        default=Path("/media/lateboy/PHUC/DRONE_NCKH/logs/landing_benchmark.csv"),
        help="Path to landing_benchmark.csv",
    )
    args = parser.parse_args()

    if not args.csv.is_file():
        print(f"[INFO] No benchmark CSV found at {args.csv}. Run simulation first.")
        return

    by_pad: Dict[int, List[dict]] = defaultdict(list)
    with args.csv.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            by_pad[int(row["pad_id"])].append(
                {
                    "err_xy": float(row["err_xy"]),
                    "z_final": float(row["z_final"]),
                    "duration_s": float(row["duration_s"]),
                    "reason": row["reason"],
                }
            )

    print("\n=== Stage A2 Landing Benchmark Summary ===")
    print(f"Source: {args.csv}")
    print(f"{'Pad':<5} {'Runs':<5} {'Baseline':<10} {'Mean XY':<10} {'Max XY':<10} {'Mean Z':<9} {'Mean Dur':<9}")
    print("-" * 64)

    all_err = []
    for pad_id in sorted(by_pad.keys()):
        rows = by_pad[pad_id]
        errs = [r["err_xy"] for r in rows]
        zs = [r["z_final"] for r in rows]
        durs = [r["duration_s"] for r in rows]
        all_err.extend(errs)
        base = BASELINE_ERR_XY.get(pad_id, float("nan"))
        print(
            f"P{pad_id:<4} {len(rows):<5} {base:<10.3f} "
            f"{sum(errs)/len(errs):<10.4f} {max(errs):<10.4f} "
            f"{sum(zs)/len(zs):<9.3f} {sum(durs)/len(durs):<9.2f}"
        )

    if all_err:
        print("-" * 64)
        print(
            f"OVERALL ({len(all_err)} landings): "
            f"Mean XY = {sum(all_err)/len(all_err):.4f} m | "
            f"Max XY = {max(all_err):.4f} m | "
            f"KPI (< 0.05 m): {'PASS' if max(all_err) < 0.05 else 'NEEDS TUNING'}"
        )


if __name__ == "__main__":
    main()
