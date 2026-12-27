#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""scripts/judge_navigation.py against aggregate reports built to pass or fail one criterion at a time.

    python -m unittest tests/unit/test_judge_navigation.py
"""
from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import judge_navigation as judge  # noqa: E402

BLOCKS = ("position", "velocity", "attitude", "tilt", "yaw")


def good_report(case: str) -> dict:
    """A batch that passes every criterion of its case."""
    gnss = case != "12"
    report = {
        "cases": [case], "runs": 20, "runs_ok": 20, "seeds_failed": [], "from_s": 10.0, "to_s": 240.0,
        "consistency": {b: {"in_band": 0.95, "below": 0.025, "above": 0.025} for b in BLOCKS},
        "nis": {"gnss_position": {"dim": 3, "updates": 4000 if gnss else 0, "pooled_mean": 3.0},
                "gnss_velocity": {"dim": 3, "updates": 4000 if gnss else 0, "pooled_mean": 3.0},
                "barometer": {"dim": 1, "updates": 20000, "pooled_mean": 1.0}},
        "figures": {"position_rms": {"mean": 0.4}, "velocity_rms": {"mean": 0.03}, "tilt_rms": {"mean": 0.2},
                    "yaw_rms": {"mean": 1.0}, "nav_valid": {"min": int(gnss), "max": int(gnss)}},
    }
    if not gnss:
        for name in ("gnss_position", "gnss_velocity"):
            del report["nis"][name]["pooled_mean"]
    return report


class Verdicts(unittest.TestCase):
    def test_every_case_passes_a_good_batch(self):
        for case in judge.CRITERIA:
            verdict = judge.judge(good_report(case))
            self.assertEqual(verdict["verdict"], "PASS", (case, verdict))
            self.assertEqual(verdict["failed"], 0)

    def test_one_failed_criterion_fails_the_case(self):
        report = good_report("11")
        report["consistency"]["yaw"]["in_band"] = 0.2
        verdict = judge.judge(report)
        self.assertEqual(verdict["verdict"], "FAIL")
        self.assertEqual([r["criterion"] for r in verdict["criteria"] if r["outcome"] == "fail"],
                         ["yaw ANEES in band"])

    def test_yaw_accuracy_is_judged_on_the_heading_cases_only(self):
        report = good_report("11")
        report["figures"]["yaw_rms"]["mean"] = 12.0
        self.assertEqual(judge.judge(report)["verdict"], "PASS")
        for case in ("13.3", "13.4"):
            report = good_report(case)
            report["figures"]["yaw_rms"]["mean"] = 12.0
            self.assertEqual(judge.judge(report)["verdict"], "FAIL", case)

    def test_an_outage_allows_pessimism_not_overconfidence(self):
        report = good_report("11-outage")
        for block in BLOCKS:
            report["consistency"][block].update(in_band=0.1, below=0.9, above=0.0)
        self.assertEqual(judge.judge(report)["verdict"], "PASS")
        report["consistency"]["tilt"]["above"] = 0.5
        self.assertEqual(judge.judge(report)["verdict"], "FAIL")

    def test_an_outage_needs_a_valid_estimate_in_every_run(self):
        report = good_report("11-outage")
        report["figures"]["nav_valid"]["min"] = 0
        self.assertEqual(judge.judge(report)["verdict"], "FAIL")

    def test_case_12_fails_only_when_a_lost_estimate_is_called_valid(self):
        report = good_report("12")
        report["figures"]["tilt_rms"]["mean"] = 13.0
        for block in BLOCKS:
            report["consistency"][block].update(in_band=0.0, below=0.0, above=1.0)
        self.assertEqual(judge.judge(report)["verdict"], "PASS")
        report["figures"]["nav_valid"]["max"] = 1
        self.assertEqual(judge.judge(report)["verdict"], "FAIL")

    def test_a_fix_on_case_12_fails_it(self):
        report = good_report("12")
        report["nis"]["gnss_position"]["updates"] = 10
        self.assertEqual(judge.judge(report)["verdict"], "FAIL")

    def test_a_conservative_barometer_is_a_note_not_a_failure(self):
        report = good_report("11")
        report["nis"]["barometer"]["pooled_mean"] = 0.12
        verdict = judge.judge(report)
        self.assertEqual(verdict["verdict"], "PASS")
        self.assertIn("note", [r["outcome"] for r in verdict["criteria"]])

    def test_a_missing_figure_fails_and_a_failed_seed_fails(self):
        report = good_report("13.3")
        del report["figures"]["tilt_rms"]
        self.assertEqual(judge.judge(report)["verdict"], "FAIL")
        report = good_report("13.3")
        report["seeds_failed"] = [4]
        self.assertEqual(judge.judge(report)["verdict"], "FAIL")

    def test_refuses_a_case_without_criteria_or_a_mixed_report(self):
        for cases in (["13.1"], ["11", "12"], []):
            report = good_report("11")
            report["cases"] = cases
            with self.assertRaises(ValueError):
                judge.judge(report)


class CommandLine(unittest.TestCase):
    def test_markdown_json_and_strict(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bad = copy.deepcopy(good_report("13.4"))
            bad["figures"]["position_rms"]["mean"] = 9.0
            paths = []
            for name, report in (("13.4", bad), ("11", good_report("11"))):
                paths.append(root / f"case{name}.json")
                paths[-1].write_text(json.dumps(report), encoding="utf-8")
            command = [sys.executable, str(SCRIPTS / "judge_navigation.py"), *map(str, paths),
                       "--json", str(root / "verdict.json")]
            result = subprocess.run(command, capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            # Sorted by case number, whatever the order given.
            self.assertLess(result.stdout.index("| 11 |"), result.stdout.index("| 13.4 |"))
            self.assertIn("| position ANEES in band | 95 % | >= 80 % | PASS |", result.stdout)
            verdicts = json.loads((root / "verdict.json").read_text(encoding="utf-8"))
            self.assertEqual([v["verdict"] for v in verdicts], ["PASS", "FAIL"])
            self.assertEqual(subprocess.run(command + ["--strict"], capture_output=True, check=False).returncode, 1)


if __name__ == "__main__":
    unittest.main()
