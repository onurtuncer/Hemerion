#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""The verdict on the navigation filter per check-case (sensor fusion step 10, "judge").

Reads the JSON scripts/aggregate_navigation_batch.py --json writes for each case's Monte Carlo batch and
applies that case's criteria from CRITERIA below. Every criterion is a figure of the batch, a comparison and
a threshold; each is reported with its value, and a case passes when none of its "fail" criteria fails.
"note" criteria are reported but never fail a case.

The criteria, and why (doc/gnc_navigation.rst, "Judging", says the same at more length):

  Consistency   The Monte Carlo ANEES of position, velocity, tilt and yaw inside its 95 % chi-square band for
                at least 80 % of the samples (a consistent filter puts about 95 % there; 80 leaves room for the
                band's own sampling scatter and the diagonal NEES). After a loss of GNSS (11-outage) the filter
                may be pessimistic but must not be overconfident: at most 20 % above.
  NIS           Pooled GNSS position and velocity NIS within 20 % of 3: the measurement model matches the
                receiver. The barometer is reported (a NIS far below 1 is noise set conservatively, which is
                safe), and fails only above 1.5.
  Accuracy      With GNSS, mean over the seeds of the rms error: position 1.5 m (the receiver's own
                horizontal sigma: fusion must not be worse than one fix), velocity 0.1 m/s (its speed sigma),
                tilt 0.5 deg. Yaw 2 deg on 13.3 and 13.4, whose turn and offset make heading observable; no
                yaw bound on case 11, where heading is not observable without a magnetometer and only its
                honesty is judged.
  Outage        11-outage: case 11 with GNSS for 60 s, then none for 140 s. Declared valid in every run; mean over
                the seeds of the rms error at most 150 m, 4 m/s and 0.5 deg of tilt, about twice what 11 seeds
                gave (86 m, 2.0 m/s, 0.25 deg; 2026-12-25).
  Never aligned Case 12: no 3D fix in any run (otherwise the case no longer tests what it is for), and the estimate
                never declared valid. Its consistency is reported as notes: without GNSS from the start it is lost.

The window is the aggregate's: run the aggregation with --from-s 10 (what step10-monte-carlo.yml does), past
the first convergence and through the manoeuvres (13.3 turns at 15 s, 13.4 steps at 20 s).

Writes the verdict as Markdown (stdout, or --markdown) and JSON (--json). Exit 0, or with --strict 1 when any
case fails; 2 when a report cannot be read or names a case with no criteria.

    python scripts/judge_navigation.py results/mc/case11.json results/mc/case13.3.json --markdown verdict.md
"""
from __future__ import annotations

import argparse
import json
import math
import operator
import sys
from pathlib import Path
from typing import Callable

# One criterion: (label, figure path in the aggregate's JSON, comparison, threshold, level).
Criterion = tuple[str, str, str, float, str]
OPS: dict[str, Callable[[float, float], bool]] = {"<=": operator.le, ">=": operator.ge, "==": operator.eq}


def _consistency(blocks: tuple[str, ...], no_gnss: str = "") -> list[Criterion]:
    """`no_gnss`: the level of a flight without GNSS, judged for overconfidence only."""
    if no_gnss:
        return [(f"{b} ANEES above band", f"consistency.{b}.above", "<=", 0.20, no_gnss) for b in blocks]
    return [(f"{b} ANEES in band", f"consistency.{b}.in_band", ">=", 0.80, "fail") for b in blocks]


_BLOCKS = ("position", "velocity", "tilt", "yaw")
_GNSS_NIS: list[Criterion] = [
    ("GNSS position NIS >= 0.8 x 3", "nis.gnss_position.pooled_mean", ">=", 2.4, "fail"),
    ("GNSS position NIS <= 1.2 x 3", "nis.gnss_position.pooled_mean", "<=", 3.6, "fail"),
    ("GNSS velocity NIS >= 0.8 x 3", "nis.gnss_velocity.pooled_mean", ">=", 2.4, "fail"),
    ("GNSS velocity NIS <= 1.2 x 3", "nis.gnss_velocity.pooled_mean", "<=", 3.6, "fail"),
]
_BARO_NIS: list[Criterion] = [
    ("barometer NIS <= 1.5", "nis.barometer.pooled_mean", "<=", 1.5, "fail"),
    ("barometer NIS >= 0.5 (below: noise set conservatively)", "nis.barometer.pooled_mean", ">=", 0.5, "note"),
]
_GNSS_ACCURACY: list[Criterion] = [
    ("position rms [m]", "figures.position_rms.mean", "<=", 1.5, "fail"),
    ("velocity rms [m/s]", "figures.velocity_rms.mean", "<=", 0.1, "fail"),
    ("tilt rms [deg]", "figures.tilt_rms.mean", "<=", 0.5, "fail"),
]
_HEADING: list[Criterion] = [("yaw rms [deg]", "figures.yaw_rms.mean", "<=", 2.0, "fail")]

CRITERIA: dict[str, list[Criterion]] = {
    "11": _consistency(_BLOCKS) + _GNSS_NIS + _BARO_NIS + _GNSS_ACCURACY,
    "11-outage": [("declared valid in every run", "figures.nav_valid.min", "==", 1, "fail"),
                  ("position rms [m]", "figures.position_rms.mean", "<=", 150.0, "fail"),
                  ("velocity rms [m/s]", "figures.velocity_rms.mean", "<=", 4.0, "fail"),
                  ("tilt rms [deg]", "figures.tilt_rms.mean", "<=", 0.5, "fail")]
    + _consistency(_BLOCKS, no_gnss="fail") + _GNSS_NIS + _BARO_NIS,
    "12": [("3D fixes over the batch", "nis.gnss_position.updates", "==", 0, "fail"),
           ("declared valid in no run", "figures.nav_valid.max", "==", 0, "fail")]
    + _consistency(_BLOCKS, no_gnss="note"),
    "13.3": _consistency(_BLOCKS) + _GNSS_NIS + _BARO_NIS + _GNSS_ACCURACY + _HEADING,
    "13.4": _consistency(_BLOCKS) + _GNSS_NIS + _BARO_NIS + _GNSS_ACCURACY + _HEADING,
}
ROLE = {"11": "baseline", "11-outage": "GNSS lost after 60 s", "12": "never aligned (no GNSS)", "13.3": "heading change", "13.4": "lateral offset"}


def lookup(report: dict, path: str) -> float | None:
    node: object = report
    for part in path.split("."):
        if not isinstance(node, dict) or part not in node:
            return None
        node = node[part]
    return float(node) if isinstance(node, (int, float)) else None


def judge(report: dict) -> dict:
    """The verdict on one case's aggregate report."""
    cases = report.get("cases") or []
    if len(cases) != 1 or cases[0] not in CRITERIA:
        raise ValueError(f"a report must hold exactly one case with criteria ({', '.join(CRITERIA)}), not {cases}")
    case = cases[0]
    results = []
    for label, path, op, threshold, level in CRITERIA[case]:
        value = lookup(report, path)
        if value is None or not math.isfinite(value):
            outcome = "fail" if level == "fail" else "note"
            passed = False
        else:
            passed = OPS[op](value, threshold)
            outcome = "pass" if passed else level
        results.append({"criterion": label, "figure": path, "value": value, "op": op, "threshold": threshold,
                        "level": level, "outcome": outcome})
    failed = [r for r in results if r["outcome"] == "fail"]
    if report.get("seeds_failed"):
        failed.append({"criterion": f"runs failed: seeds {report['seeds_failed']}", "outcome": "fail"})
        results.append(failed[-1])
    return {"case": case, "role": ROLE[case], "runs": report.get("runs_ok"), "window_s": [report.get("from_s"),
            report.get("to_s")], "verdict": "PASS" if not failed else "FAIL", "failed": len(failed),
            "criteria": results}


def format_value(value: float | None, op: str, threshold: float, percent: bool) -> tuple[str, str]:
    """Shares of samples (the consistency figures) as percentages, everything else as it is."""
    scale, unit = (100.0, " %") if percent else (1.0, "")
    shown = "--" if value is None else f"{scale * value:.4g}{unit}"
    return shown, f"{op} {scale * threshold:g}{unit}"


def markdown(verdicts: list[dict]) -> str:
    lines = ["## Navigation verdict", "", "| case | role | runs | window | verdict | failed |",
             "|---|---|---:|---|---|---:|"]
    for v in verdicts:
        window = v["window_s"]
        lines.append(f"| {v['case']} | {v['role']} | {v['runs']} | {window[0]:g}-{window[1]:g} s | "
                     f"**{v['verdict']}** | {v['failed']} |")
    for v in verdicts:
        lines += ["", f"### Case {v['case']} ({v['role']}): {v['verdict']}", "",
                  "| criterion | value | threshold | outcome |", "|---|---:|---:|---|"]
        for r in v["criteria"]:
            if "figure" not in r:
                lines.append(f"| {r['criterion']} | | | {r['outcome'].upper()} |")
                continue
            value, threshold = format_value(r["value"], r["op"], r["threshold"], r["figure"].startswith("consistency."))
            lines.append(f"| {r['criterion']} | {value} | {threshold} | {r['outcome'].upper()} |")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("reports", type=Path, nargs="+", help="aggregate_navigation_batch.py --json, one per case")
    parser.add_argument("--markdown", type=Path, help="write the verdict here instead of stdout")
    parser.add_argument("--json", type=Path, help="write the verdict as JSON here")
    parser.add_argument("--strict", action="store_true", help="exit 1 when any case fails")
    args = parser.parse_args()

    verdicts = []
    for path in args.reports:
        try:
            verdicts.append(judge(json.loads(path.read_text(encoding="utf-8"))))
        except (OSError, ValueError) as error:
            print(f"{path}: {error}", file=sys.stderr)
            return 2
    verdicts.sort(key=lambda v: ([int(p) for p in v["case"].removesuffix("-outage").split(".")], v["case"]))
    text = markdown(verdicts)
    if args.markdown is not None:
        args.markdown.parent.mkdir(parents=True, exist_ok=True)
        args.markdown.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(verdicts, indent=2) + "\n", encoding="utf-8")
    return 1 if args.strict and any(v["verdict"] == "FAIL" for v in verdicts) else 0


if __name__ == "__main__":
    sys.exit(main())
