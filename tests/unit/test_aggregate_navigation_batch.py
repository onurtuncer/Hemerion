#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""scripts/aggregate_navigation_batch.py against synthetic gnc.fmu runs whose consistency is known, and
scripts/run_navigation_batch.py's seed list.

    python -m unittest tests/unit/test_aggregate_navigation_batch.py
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import aggregate_navigation_batch as agg  # noqa: E402
import run_navigation_batch as runner  # noqa: E402

SAMPLES = 400  # 4 s at the IMU's 0.01 s


def write_run(root: Path, seed: int, sigma_scale: float, rng: np.random.Generator, exit_code: int = 0) -> None:
    """A run whose errors are drawn from N(0, sigma^2) and reported with sigma * sigma_scale."""
    run = root / f"case11-seed{seed}"
    (run / "results").mkdir(parents=True)
    (run / "run.json").write_text(json.dumps({"case": "11", "seed": seed, "exit_code": exit_code, "wall_s": 1.0}),
                                  encoding="utf-8")
    (run / "results" / "f16_truth.config").write_text(f"check_case=11\nseed={seed}\n", encoding="utf-8")
    (run / "results" / "nav_summary.txt").write_text(
        "gnss_fixes=40\nbaro_samples=200\nupdates_rejected=0\nupdates_too_old=1\nrewinds=4\n"
        f"nis_mean_gnss_position={2.9 + 0.01 * seed}\nnis_mean_gnss_velocity=3.1\nnis_mean_baro=0.12\n",
        encoding="utf-8")
    if exit_code != 0:
        return
    t = 0.01 * np.arange(1, SAMPLES + 1)
    columns, names = [t], ["t_s"]
    for prefix, sigma in (("p", 0.5), ("v", 0.03), ("att", 0.01)):
        error = sigma * rng.standard_normal((SAMPLES, 3))
        columns += [error, np.full((SAMPLES, 3), sigma * sigma_scale)]
        names += [f"e_{prefix}_{a}" for a in "xyz"] + [f"sig_{prefix}_{a}" for a in "xyz"]
    np.savetxt(run / "nav_errors.csv", np.column_stack(columns), delimiter=",", header=",".join(names),
               comments="", fmt="%.10g")


def aggregate(root: Path, *extra: str) -> tuple[int, str, Path]:
    out = root / "out"
    result = subprocess.run([sys.executable, str(SCRIPTS / "aggregate_navigation_batch.py"), str(root),
                             "--csv", str(out / "summary.csv"), "--anees-csv", str(out / "anees.csv"),
                             "--json", str(out / "report.json"), *extra],
                            capture_output=True, text=True, check=False)
    return result.returncode, result.stdout, out


def consistency_row(markdown: str, block: str) -> list[str]:
    for line in markdown.splitlines():
        if line.startswith(f"| {block} |") and "%" in line:
            return [cell.strip() for cell in line.strip("|").split("|")]
    raise AssertionError(f"no consistency row for {block}")


class Chi2Quantile(unittest.TestCase):
    def test_matches_tabulated_values(self):
        # chi2.ppf(0.025, 60) = 40.4817, chi2.ppf(0.975, 60) = 83.2977 (tables)
        self.assertAlmostEqual(agg.chi2_quantile(-agg.Z_975, 60), 40.4817, delta=0.05)
        self.assertAlmostEqual(agg.chi2_quantile(agg.Z_975, 60), 83.2977, delta=0.05)


class MonteCarloConsistency(unittest.TestCase):
    def test_honest_sigmas_land_in_the_band(self):
        rng = np.random.default_rng(7)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for seed in range(1, 31):
                write_run(root, seed, 1.0, rng)
            code, markdown, out = aggregate(root, "--from-s", "0")
            self.assertEqual(code, 0, markdown)
            self.assertIn("30 of 30 runs", markdown)
            # Each block's ANEES sits at its number of axes, inside its own band.
            for block, axes in (("position", 3), ("velocity", 3), ("attitude", 3), ("tilt", 2), ("yaw", 1)):
                cells = consistency_row(markdown, block)
                self.assertEqual(int(cells[1]), axes)
                self.assertAlmostEqual(float(cells[3]), float(axes), delta=0.06 * axes)
                self.assertGreater(float(cells[6].rstrip(" %")), 88.0)
            with (out / "anees.csv").open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), SAMPLES)
            report = json.loads((out / "report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["runs_ok"], 30)
            self.assertEqual(report["cases"], ["11"])
            low, high = agg.anees_band(1, 30)
            self.assertAlmostEqual(report["consistency"]["yaw"]["band_low"], low)
            self.assertAlmostEqual(report["consistency"]["yaw"]["band_high"], high)
            self.assertIn("tilt_rms", report["figures"])

    def test_a_scripted_outage_is_its_own_case(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / "run"
            (run / "results").mkdir(parents=True)
            (run / "run.json").write_text(json.dumps({"case": "11-outage", "seed": 1, "exit_code": 0}), encoding="utf-8")
            sidecar = run / "results" / "f16_truth.config"
            sidecar.write_text("check_case=11\nseed=1\n", encoding="utf-8")
            self.assertEqual(agg.Run(run).case, "11")
            sidecar.write_text("gps_outage_start_s=60\ngps_outage_end_s=201\ncheck_case=11\nseed=1\n", encoding="utf-8")
            self.assertEqual(agg.Run(run).case, "11-outage")

    def test_inflated_sigmas_fall_below(self):
        rng = np.random.default_rng(8)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for seed in range(1, 21):
                write_run(root, seed, 3.0, rng)
            _, markdown, _ = aggregate(root)
            cells = consistency_row(markdown, "attitude")
            self.assertAlmostEqual(float(cells[3]), 3.0 / 9.0, delta=0.05)
            self.assertEqual(cells[7], "100.0 %")  # every sample below the band

    def test_a_failed_seed_is_named_and_strict_fails(self):
        rng = np.random.default_rng(9)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for seed in (1, 2, 3):
                write_run(root, seed, 1.0, rng, exit_code=1 if seed == 2 else 0)
            code, markdown, out = aggregate(root)
            self.assertEqual(code, 0)
            self.assertIn("2 of 3 runs", markdown)
            self.assertIn("seeds 2", markdown)
            # The window defaults to the second half of the shortest run.
            self.assertIn("window 2 s", markdown)
            # Pooled NIS weights each run by its updates: (2.91 + 2.93) / 2, the failed seed left out.
            self.assertIn("| gnss_position | 80 | 2.920 |", markdown)
            with (out / "summary.csv").open(encoding="utf-8") as f:
                self.assertEqual([row["seed"] for row in csv.DictReader(f)], ["1", "2", "3"])
            self.assertEqual(aggregate(root, "--strict")[0], 1)

    def test_no_run_is_exit_2(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(aggregate(Path(tmp))[0], 2)


class Seeds(unittest.TestCase):
    def test_ranges_and_lists(self):
        self.assertEqual(runner.parse_seeds("1-3,7,9-10"), [1, 2, 3, 7, 9, 10])

    def test_refuses_zero_repeats_and_falling_ranges(self):
        for text in ("0-3", "1,1", "5-2", "x"):
            with self.assertRaises(argparse.ArgumentTypeError):
                runner.parse_seeds(text)


if __name__ == "__main__":
    unittest.main()
