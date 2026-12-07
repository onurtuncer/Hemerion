#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""One table from a seeded Monte Carlo batch of gnc.fmu runs (sensor fusion step 10).

Each run is a directory written by scripts/run_navigation_batch.py: run.json (case, seed, exit status),
results/f16_truth.config, results/nav_summary.txt (the GNC FMU's counters and NIS means) and nav_errors.csv
(compare_navigation.py --errors-csv: per IMU sample, estimate - truth and the filter's sigma per axis of
position, velocity and attitude). Give run directories, or directories to search for them (any depth).

Per run, over the statistics window (--from-s; default the second half of the shortest run, as
aggregate_replay_summaries.py reads EKFReplay's "second half"):

  rms, final         error norm, in m, m/s and deg
  z rms, in 3 sigma  per-axis error over the filter's sigma
  NEES               time average of sum_axes (e / sigma)^2, expected 3 (diagonal: the FMU logs sigmas, not
                     the full covariance, so cross-axis correlation is left out -- compare_navigation.py's figure)
  NIS                the FMU's mean per measurement kind over the whole run, expected 3, 3 and 1

and over the seeds, the Monte Carlo consistency test (Bar-Shalom, Li and Kirubarajan, sec. 5.4):

  ANEES(t) = (1/N) sum_runs NEES_run(t); under a consistent filter N * ANEES(t) ~ chi2(3N), so the 95 %
  two-sided band is [chi2_0.025(3N), chi2_0.975(3N)] / N. Reported: the time average of ANEES and the share
  of samples in the window whose ANEES lies inside the band (about 95 % for a consistent filter; well below
  it from beneath means pessimistic sigmas, from above optimistic ones).
  Pooled NIS = updates-weighted mean over the runs, against dim +- 1.96 sqrt(2 dim / updates), which treats
  the updates as independent and so is only a guide.

Writes Markdown (stdout, or --markdown), the per-run table as CSV (--csv) and ANEES(t) per block with its
band (--anees-csv). Nothing is judged here: exit 0 when at least one run has errors to read (with --strict,
only when every run exited 0 and has them), 2 when none has.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

BLOCKS = (("position", "p", "m", 1.0), ("velocity", "v", "m/s", 1.0), ("attitude", "att", "deg", 180.0 / math.pi))
NIS = (("gnss_position", "nis_mean_gnss_position", "gnss_fixes", 3),
       ("gnss_velocity", "nis_mean_gnss_velocity", "gnss_fixes", 3),
       ("barometer", "nis_mean_baro", "baro_samples", 1))
Z_975 = 1.959963984540054


def chi2_quantile(p_z: float, dof: float) -> float:
    """Wilson-Hilferty: the chi-square quantile whose standard-normal equivalent is p_z (about 1 % at 9 dof, finer above)."""
    a = 2.0 / (9.0 * dof)
    return dof * (1.0 - a + p_z * math.sqrt(a)) ** 3


def read_key_values(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    if path.is_file():
        for line in path.read_text(encoding="utf-8").splitlines():
            key, sep, value = line.partition("=")
            if sep:
                values[key.strip()] = value.strip()
    return values


def find_runs(paths: list[Path]) -> list[Path]:
    runs: list[Path] = []
    for path in paths:
        candidates = [path] if (path / "run.json").is_file() else sorted(p.parent for p in path.rglob("run.json"))
        runs += [c for c in candidates if c not in runs]
    return runs


class Run:
    def __init__(self, directory: Path):
        self.directory = directory
        self.meta = json.loads((directory / "run.json").read_text(encoding="utf-8"))
        self.sidecar = read_key_values(directory / "results" / "f16_truth.config")
        self.summary = read_key_values(directory / "results" / "nav_summary.txt")
        errors = directory / "nav_errors.csv"
        self.errors: dict[str, np.ndarray] | None = None
        if errors.is_file():
            with errors.open(encoding="utf-8") as f:
                header = f.readline().strip().split(",")
            data = np.loadtxt(errors, delimiter=",", skiprows=1, ndmin=2)
            if data.size:
                self.errors = {name: data[:, i] for i, name in enumerate(header)}

    @property
    def seed(self) -> int:
        return int(self.sidecar.get("seed", self.meta.get("seed", 0)))

    @property
    def ok(self) -> bool:
        return self.meta.get("exit_code") == 0 and self.errors is not None

    def window(self, from_s: float) -> np.ndarray:
        assert self.errors is not None
        return self.errors["t_s"] >= from_s - 1e-9

    def z(self, prefix: str, keep: np.ndarray) -> np.ndarray:
        assert self.errors is not None
        e = np.column_stack([self.errors[f"e_{prefix}_{a}"][keep] for a in "xyz"])
        s = np.column_stack([self.errors[f"sig_{prefix}_{a}"][keep] for a in "xyz"])
        return e / s

    def norm(self, prefix: str, keep: np.ndarray) -> np.ndarray:
        assert self.errors is not None
        return np.linalg.norm(np.column_stack([self.errors[f"e_{prefix}_{a}"][keep] for a in "xyz"]), axis=1)


def describe(values: list[float]) -> tuple[float, float, float, float]:
    a = np.asarray(values, dtype=float)
    return float(a.mean()), float(a.std(ddof=1)) if len(a) > 1 else 0.0, float(a.min()), float(a.max())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", type=Path, nargs="+", help="run directories, or directories holding them")
    parser.add_argument("--from-s", type=float, help="start of the statistics window (default: second half)")
    parser.add_argument("--title", default="gnc.fmu Monte Carlo batch")
    parser.add_argument("--markdown", type=Path, help="write the Markdown here instead of stdout")
    parser.add_argument("--csv", type=Path, help="write the per-run table here")
    parser.add_argument("--anees-csv", type=Path, help="write ANEES(t) per block and the 95 %% band here")
    parser.add_argument("--strict", action="store_true", help="exit 1 unless every run exited 0 with errors to read")
    args = parser.parse_args()

    runs = sorted((Run(d) for d in find_runs(args.paths)), key=lambda r: r.seed)
    good = [r for r in runs if r.ok]
    if not good:
        print(f"no run with nav_errors.csv among {len(runs)} found under {', '.join(map(str, args.paths))}",
              file=sys.stderr)
        return 2
    # The common time grid: every run steps the same 0.01 s lockstep, so the IMU sample times coincide; a run cut
    # short (timeout) only shortens the window.
    t_end = min(float(r.errors["t_s"][-1]) for r in good)  # type: ignore[index]
    from_s = args.from_s if args.from_s is not None else 0.5 * t_end
    keys = [np.round(r.errors["t_s"][r.window(from_s) & (r.errors["t_s"] <= t_end + 1e-9)], 6)  # type: ignore[index]
            for r in good]
    common = keys[0]
    for k in keys[1:]:
        common = np.intersect1d(common, k)

    rows: list[dict[str, object]] = []
    for run in runs:
        row: dict[str, object] = {"seed": run.seed, "case": run.sidecar.get("check_case", run.meta.get("case", "")),
                                  "exit": run.meta.get("exit_code"), "wall_s": run.meta.get("wall_s")}
        if run.errors is not None:
            keep = run.window(from_s)
            for name, prefix, unit, scale in BLOCKS:
                z = run.z(prefix, keep)
                n = run.norm(prefix, keep)
                row[f"{name}_rms"] = float(np.sqrt(np.mean(n ** 2))) * scale
                row[f"{name}_final"] = float(n[-1]) * scale
                row[f"{name}_z_rms"] = float(np.sqrt(np.mean(z ** 2)))
                row[f"{name}_in_3sigma"] = float(np.mean(np.all(np.abs(z) <= 3.0, axis=1)))
                row[f"{name}_nees"] = float(np.mean(np.sum(z ** 2, axis=1)))
        for name, key, _, _ in NIS:
            if key in run.summary:
                row[f"nis_{name}"] = float(run.summary[key])
        for key in ("gnss_fixes", "baro_samples", "updates_rejected", "updates_too_old", "rewinds"):
            if key in run.summary:
                row[key] = int(run.summary[key])
        rows.append(row)

    # Monte Carlo ANEES on the common grid.
    n_runs = len(good)
    low, high = chi2_quantile(-Z_975, 3 * n_runs) / n_runs, chi2_quantile(Z_975, 3 * n_runs) / n_runs
    anees: dict[str, np.ndarray] = {}
    for name, prefix, _, _ in BLOCKS:
        per_run = []
        for run in good:
            t = np.round(run.errors["t_s"], 6)  # type: ignore[index]
            keep = np.isin(t, common)
            per_run.append(np.sum(run.z(prefix, keep) ** 2, axis=1))
        anees[name] = np.mean(np.vstack(per_run), axis=0)

    lines = [f"## {args.title}", "",
             f"{n_runs} of {len(runs)} runs with errors; window {from_s:g} s to {t_end:g} s "
             f"({len(common)} common IMU samples).", ""]
    seeds_failed = [str(r.seed) for r in runs if not r.ok]
    if seeds_failed:
        lines += [f"Runs without a result (non-zero exit or no errors): seeds {', '.join(seeds_failed)}.", ""]

    lines += ["### Monte Carlo consistency", "",
              f"ANEES 95 % band for {n_runs} runs (3 dof each): [{low:.3f}, {high:.3f}], expected 3.", "",
              "| block | mean ANEES | min | max | samples in band | below | above |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    for name, series in anees.items():
        inside = float(np.mean((series >= low) & (series <= high)))
        below, above = float(np.mean(series < low)), float(np.mean(series > high))
        lines.append(f"| {name} | {series.mean():.3f} | {series.min():.3f} | {series.max():.3f} | "
                     f"{100 * inside:.1f} % | {100 * below:.1f} % | {100 * above:.1f} % |")
    lines += ["", "| measurement | updates | pooled mean NIS | expected | guide band |", "|---|---:|---:|---:|---:|"]
    for name, key, count_key, dim in NIS:
        pairs = [(float(r.summary[key]), int(r.summary[count_key])) for r in good
                 if key in r.summary and count_key in r.summary and int(r.summary[count_key]) > 0]
        total = sum(n for _, n in pairs)
        if total == 0:
            lines.append(f"| {name} | 0 | -- | {dim} | -- |")
            continue
        pooled = sum(m * n for m, n in pairs) / total
        half = Z_975 * math.sqrt(2.0 * dim / total)
        lines.append(f"| {name} | {total} | {pooled:.3f} | {dim} | [{dim - half:.3f}, {dim + half:.3f}] |")

    lines += ["", "### Over the seeds", "", "| figure | mean | std | min | max |", "|---|---:|---:|---:|---:|"]
    figures = [(f"{name}_{stat}", f"{name} {label} [{unit}]" if unit else f"{name} {label}")
               for name, _, unit_name, _ in BLOCKS
               for stat, label, unit in (("rms", "rms", unit_name), ("final", "final", unit_name),
                                         ("z_rms", "z rms", ""), ("nees", "NEES", ""))]
    figures += [(f"nis_{name}", f"NIS {name}") for name, _, _, _ in NIS]
    figures += [("updates_too_old", "updates too old"), ("rewinds", "rewinds")]
    for key, label in figures:
        values = [float(row[key]) for row in rows if key in row and row.get("exit") == 0]  # type: ignore[arg-type]
        if values:
            mean, std, lo, hi = describe(values)
            lines.append(f"| {label} | {mean:.4g} | {std:.3g} | {lo:.4g} | {hi:.4g} |")

    columns = ["seed", "exit", "position_rms", "velocity_rms", "attitude_rms", "position_nees", "velocity_nees",
               "attitude_nees", "nis_gnss_position", "nis_gnss_velocity", "nis_barometer", "updates_too_old"]
    lines += ["", "### Per run", "", "| " + " | ".join(columns) + " |", "|" + "---:|" * len(columns)]
    for row in rows:
        cells = []
        for c in columns:
            value = row.get(c, "")
            cells.append(f"{value:.4g}" if isinstance(value, float) else str(value))
        lines.append("| " + " | ".join(cells) + " |")
    markdown = "\n".join(lines) + "\n"

    if args.markdown is not None:
        args.markdown.parent.mkdir(parents=True, exist_ok=True)
        args.markdown.write_text(markdown, encoding="utf-8")
    else:
        sys.stdout.write(markdown)
    if args.csv is not None:
        names = sorted({k for row in rows for k in row}, key=lambda k: (k not in ("case", "seed", "exit"), k))
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=names)
            writer.writeheader()
            writer.writerows(rows)
    if args.anees_csv is not None:
        table = np.column_stack([common] + [anees[name] for name, _, _, _ in BLOCKS]
                                + [np.full_like(common, low), np.full_like(common, high)])
        args.anees_csv.parent.mkdir(parents=True, exist_ok=True)
        np.savetxt(args.anees_csv, table, delimiter=",", comments="", fmt="%.10g",
                   header="t_s,anees_position,anees_velocity,anees_attitude,band_low,band_high")
    if args.strict and len(good) != len(runs):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
