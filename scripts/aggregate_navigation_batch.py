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

Blocks: position, velocity and attitude (3 axes each), and attitude split into tilt (LCI x and y) and yaw
(LCI z). The LCI frame is the local north-east-down frame at the origin and t = 0, so over a check-case's
tens of kilometres its z axis stays within a fraction of a degree of the local vertical and the z component of
the attitude error is the heading error.

Per run, over the statistics window (--from-s; default the second half of the shortest run, as
aggregate_replay_summaries.py reads EKFReplay's "second half"):

  rms, final         error norm, in m, m/s and deg
  z rms, in 3 sigma  per-axis error over the filter's sigma
  NEES               time average of sum_axes (e / sigma)^2, expected = the block's axes (diagonal: the FMU
                     logs sigmas, not the full covariance, so cross-axis correlation is left out --
                     compare_navigation.py's figure)
  NIS                the FMU's mean per measurement kind over the whole run, expected 3, 3 and 1

and over the seeds, the Monte Carlo consistency test (Bar-Shalom, Li and Kirubarajan, sec. 5.4):

  ANEES(t) = (1/N) sum_runs NEES_run(t); under a consistent filter N * ANEES(t) ~ chi2(nN) for a block of n
  axes, so the 95 % two-sided band is [chi2_0.025(nN), chi2_0.975(nN)] / N. Reported: the time average of
  ANEES and the share of samples in the window whose ANEES lies inside the band (about 95 % for a consistent
  filter; below it means pessimistic sigmas, above it optimistic ones).
  Pooled NIS = updates-weighted mean over the runs, against dim +- 1.96 sqrt(2 dim / updates), which treats
  the updates as independent and so is only a guide.

Writes Markdown (stdout, or --markdown), the per-run table as CSV (--csv), ANEES(t) per block with its band
(--anees-csv) and every figure as one JSON object (--json; scripts/judge_navigation.py reads it). Nothing is
judged here: exit 0 when at least one run has errors to read (with --strict, only when every run exited 0 and
has them), 2 when none has.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

DEG = 180.0 / math.pi
# name, column prefix, axes, unit, scale to unit
BLOCKS = (("position", "p", "xyz", "m", 1.0),
          ("velocity", "v", "xyz", "m/s", 1.0),
          ("attitude", "att", "xyz", "deg", DEG),
          ("tilt", "att", "xy", "deg", DEG),
          ("yaw", "att", "z", "deg", DEG))
NIS = (("gnss_position", "nis_mean_gnss_position", "gnss_fixes", 3),
       ("gnss_velocity", "nis_mean_gnss_velocity", "gnss_fixes", 3),
       ("barometer", "nis_mean_baro", "baro_samples", 1))
Z_975 = 1.959963984540054


def chi2_quantile(p_z: float, dof: float) -> float:
    """Wilson-Hilferty: the chi-square quantile whose standard-normal equivalent is p_z (about 1 % at 9 dof, finer above)."""
    a = 2.0 / (9.0 * dof)
    return dof * (1.0 - a + p_z * math.sqrt(a)) ** 3


def anees_band(axes: int, runs: int) -> tuple[float, float]:
    return chi2_quantile(-Z_975, axes * runs) / runs, chi2_quantile(Z_975, axes * runs) / runs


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
    def case(self) -> str:
        """The check-case, "-outage" added when the flight lost GNSS on purpose (--gps-outage)."""
        case = str(self.sidecar.get("check_case", self.meta.get("case", "")))
        return case + "-outage" if "gps_outage_start_s" in self.sidecar and not case.endswith("-outage") else case

    @property
    def ok(self) -> bool:
        return self.meta.get("exit_code") == 0 and self.errors is not None

    def window(self, from_s: float) -> np.ndarray:
        assert self.errors is not None
        return self.errors["t_s"] >= from_s - 1e-9

    def z(self, prefix: str, axes: str, keep: np.ndarray) -> np.ndarray:
        assert self.errors is not None
        e = np.column_stack([self.errors[f"e_{prefix}_{a}"][keep] for a in axes])
        s = np.column_stack([self.errors[f"sig_{prefix}_{a}"][keep] for a in axes])
        return e / s

    def norm(self, prefix: str, axes: str, keep: np.ndarray) -> np.ndarray:
        assert self.errors is not None
        return np.linalg.norm(np.column_stack([self.errors[f"e_{prefix}_{a}"][keep] for a in axes]), axis=1)


def describe(values: list[float]) -> dict[str, float]:
    a = np.asarray(values, dtype=float)
    return {"mean": float(a.mean()), "std": float(a.std(ddof=1)) if len(a) > 1 else 0.0,
            "min": float(a.min()), "max": float(a.max())}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", type=Path, nargs="+", help="run directories, or directories holding them")
    parser.add_argument("--from-s", type=float, help="start of the statistics window (default: second half)")
    parser.add_argument("--title", default="gnc.fmu Monte Carlo batch")
    parser.add_argument("--markdown", type=Path, help="write the Markdown here instead of stdout")
    parser.add_argument("--csv", type=Path, help="write the per-run table here")
    parser.add_argument("--anees-csv", type=Path, help="write ANEES(t) per block and the 95 %% band here")
    parser.add_argument("--json", type=Path, help="write every figure here as one JSON object")
    parser.add_argument("--strict", action="store_true", help="exit 1 unless every run exited 0 with errors to read")
    args = parser.parse_args()

    runs = sorted((Run(d) for d in find_runs(args.paths)), key=lambda r: r.seed)
    good = [r for r in runs if r.ok]
    if not good:
        print(f"no run with nav_errors.csv among {len(runs)} found under {', '.join(map(str, args.paths))}",
              file=sys.stderr)
        return 2
    # The common time grid: every run steps the same 0.004 s lockstep, so the IMU sample times coincide; a run cut
    # short (timeout) only shortens the window.
    t_end = min(float(r.errors["t_s"][-1]) for r in good)  # type: ignore[index]
    from_s = args.from_s if args.from_s is not None else 0.5 * t_end
    keys = [np.round(r.errors["t_s"][r.window(from_s) & (r.errors["t_s"] <= t_end + 1e-9)], 6)  # type: ignore[index]
            for r in good]
    common = keys[0]
    for k in keys[1:]:
        common = np.intersect1d(common, k)
    cases = sorted({r.case for r in runs})

    rows: list[dict[str, object]] = []
    for run in runs:
        row: dict[str, object] = {"seed": run.seed, "case": run.case,
                                  "exit": run.meta.get("exit_code"), "wall_s": run.meta.get("wall_s")}
        if run.errors is not None:
            keep = run.window(from_s)
            for name, prefix, axes, _, scale in BLOCKS:
                z = run.z(prefix, axes, keep)
                n = run.norm(prefix, axes, keep)
                row[f"{name}_rms"] = float(np.sqrt(np.mean(n ** 2))) * scale
                row[f"{name}_max"] = float(np.max(n)) * scale
                row[f"{name}_final"] = float(n[-1]) * scale
                row[f"{name}_z_rms"] = float(np.sqrt(np.mean(z ** 2)))
                row[f"{name}_in_3sigma"] = float(np.mean(np.all(np.abs(z) <= 3.0, axis=1)))
                row[f"{name}_nees"] = float(np.mean(np.sum(z ** 2, axis=1)))
        for name, key, _, _ in NIS:
            if key in run.summary:
                row[f"nis_{name}"] = float(run.summary[key])
        for key in ("gnss_fixes", "baro_samples", "updates_rejected", "updates_too_old", "rewinds", "nav_valid"):
            if key in run.summary:
                row[key] = int(run.summary[key])
        rows.append(row)

    # Monte Carlo ANEES on the common grid.
    n_runs = len(good)
    anees: dict[str, np.ndarray] = {}
    consistency: dict[str, dict[str, float]] = {}
    for name, prefix, axes, _, _ in BLOCKS:
        per_run = []
        for run in good:
            t = np.round(run.errors["t_s"], 6)  # type: ignore[index]
            keep = np.isin(t, common)
            per_run.append(np.sum(run.z(prefix, axes, keep) ** 2, axis=1))
        series = np.mean(np.vstack(per_run), axis=0)
        anees[name] = series
        low, high = anees_band(len(axes), n_runs)
        consistency[name] = {"axes": len(axes), "band_low": low, "band_high": high, "mean": float(series.mean()),
                             "min": float(series.min()), "max": float(series.max()),
                             "in_band": float(np.mean((series >= low) & (series <= high))),
                             "below": float(np.mean(series < low)), "above": float(np.mean(series > high))}

    nis: dict[str, dict[str, float]] = {}
    for name, key, count_key, dim in NIS:
        pairs = [(float(r.summary[key]), int(r.summary[count_key])) for r in good
                 if key in r.summary and count_key in r.summary and int(r.summary[count_key]) > 0]
        total = sum(n for _, n in pairs)
        if total:
            half = Z_975 * math.sqrt(2.0 * dim / total)
            nis[name] = {"dim": dim, "updates": total, "pooled_mean": sum(m * n for m, n in pairs) / total,
                         "band_low": dim - half, "band_high": dim + half}
        else:
            nis[name] = {"dim": dim, "updates": 0}

    figures: dict[str, dict[str, float]] = {}
    for key in sorted({k for row in rows for k in row} - {"seed", "case", "exit", "wall_s"}):
        values = [float(row[key]) for row in rows if key in row and row.get("exit") == 0]  # type: ignore[arg-type]
        if values:
            figures[key] = describe(values)

    lines = [f"## {args.title}", "",
             f"{n_runs} of {len(runs)} runs with errors; window {from_s:g} s to {t_end:g} s "
             f"({len(common)} common IMU samples).", ""]
    seeds_failed = [str(r.seed) for r in runs if not r.ok]
    if seeds_failed:
        lines += [f"Runs without a result (non-zero exit or no errors): seeds {', '.join(seeds_failed)}.", ""]

    lines += ["### Monte Carlo consistency", "",
              f"ANEES over {n_runs} runs against its 95 % band; expected = the block's axes.", "",
              "| block | axes | band | mean ANEES | min | max | samples in band | below | above |",
              "|---|---:|---|---:|---:|---:|---:|---:|---:|"]
    for name, c in consistency.items():
        lines.append(f"| {name} | {c['axes']} | [{c['band_low']:.3f}, {c['band_high']:.3f}] | {c['mean']:.3f} | "
                     f"{c['min']:.3f} | {c['max']:.3f} | {100 * c['in_band']:.1f} % | {100 * c['below']:.1f} % | "
                     f"{100 * c['above']:.1f} % |")
    lines += ["", "| measurement | updates | pooled mean NIS | expected | guide band |", "|---|---:|---:|---:|---:|"]
    for name, n in nis.items():
        if n["updates"] == 0:
            lines.append(f"| {name} | 0 | -- | {n['dim']} | -- |")
        else:
            lines.append(f"| {name} | {n['updates']} | {n['pooled_mean']:.3f} | {n['dim']} | "
                         f"[{n['band_low']:.3f}, {n['band_high']:.3f}] |")

    lines += ["", "### Over the seeds", "", "| figure | mean | std | min | max |", "|---|---:|---:|---:|---:|"]
    labels = [(f"{name}_{stat}", f"{name} {label} [{unit}]" if unit else f"{name} {label}")
              for name, _, _, unit_name, _ in BLOCKS
              for stat, label, unit in (("rms", "rms", unit_name), ("final", "final", unit_name),
                                        ("z_rms", "z rms", ""), ("nees", "NEES", ""))]
    labels += [(f"nis_{name}", f"NIS {name}") for name, _, _, _ in NIS]
    labels += [("updates_too_old", "updates too old"), ("rewinds", "rewinds"),
               ("nav_valid", "estimate declared valid (1) or not (0)")]
    for key, label in labels:
        if key in figures:
            f = figures[key]
            lines.append(f"| {label} | {f['mean']:.4g} | {f['std']:.3g} | {f['min']:.4g} | {f['max']:.4g} |")

    columns = ["seed", "exit", "position_rms", "velocity_rms", "tilt_rms", "yaw_rms", "position_nees",
               "velocity_nees", "tilt_nees", "yaw_nees", "nis_gnss_position", "nis_gnss_velocity", "nis_barometer"]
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
        names = [name for name, _, _, _, _ in BLOCKS]
        table = np.column_stack([common] + [anees[name] for name in names]
                                + [np.full_like(common, consistency[name][edge])
                                   for name in names for edge in ("band_low", "band_high")])
        header = ["t_s"] + [f"anees_{name}" for name in names] + [f"{edge}_{name}" for name in names
                                                                  for edge in ("band_low", "band_high")]
        args.anees_csv.parent.mkdir(parents=True, exist_ok=True)
        np.savetxt(args.anees_csv, table, delimiter=",", comments="", fmt="%.10g", header=",".join(header))
    if args.json is not None:
        report = {"title": args.title, "cases": cases, "runs": len(runs), "runs_ok": n_runs,
                  "seeds_failed": [int(s) for s in seeds_failed], "from_s": from_s, "to_s": t_end,
                  "samples": int(len(common)), "consistency": consistency, "nis": nis, "figures": figures}
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.strict and len(good) != len(runs):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
