#!/usr/bin/env python3
"""Print the mean ANEES against time, every 20 s, from an aggregate_navigation_batch.py --anees-csv file.

Read it for where a block leaves its band: from the start (the initial covariance), as a drift (model error that
the process noise does not cover) or in steps (at a manoeuvre). The last row is the 95 % band.
"""
import csv
import sys


def main() -> int:
    path, case = sys.argv[1], sys.argv[2]
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print(f"no ANEES rows for case {case}")
        return 1
    blocks = [k[len("anees_"):] for k in rows[0] if k.startswith("anees_")]
    print(f"\n#### Case {case}: mean ANEES over the seeds against time\n")
    print("| t [s] | " + " | ".join(blocks) + " |")
    print("|---:|" + "---:|" * len(blocks))
    for r in rows:
        t = float(r["t_s"])
        if abs(t / 20.0 - round(t / 20.0)) < 1e-6:
            print(f"| {t:.0f} | " + " | ".join(f"{float(r['anees_' + b]):.3g}" for b in blocks) + " |")
    last = rows[-1]
    print("| band | " + " | ".join(f"{float(last['band_low_' + b]):.2f}-{float(last['band_high_' + b]):.2f}"
                                    for b in blocks) + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
