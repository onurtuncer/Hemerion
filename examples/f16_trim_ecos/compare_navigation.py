#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""The flight computer's navigation estimate against the plant truth (sensor fusion step 10).

f16_flight_computer --nav-config writes nav_estimate.csv -- the filter's state and its own sigmas after each IMU
sample, in the launch-centred inertial frame (LCI) -- and nav_updates.csv, one row per measurement update. This
script maps the host's truth log into the same frame, the way modules/gnc/lci_frame.h and Aetherion's replay do,
and reports how far the estimate is from it, in metres and in the filter's own sigmas:

  position, velocity    estimate - truth in LCI, per axis
  attitude              phi with R_est = exp([phi]x) R_true, world frame, per axis
  NIS                   per measurement kind, against its dimension (3, 3, 1)
  delay                 applied_at_s - t_s per GNSS update: what the rewind absorbed

The figures are the filter's view of itself, so the sigma-normalised columns are the ones that say whether it is
honest; the metre columns say whether it is useful. Nothing here fails a run unless a limit is given
(--max-position-error-m, --max-normalised-error), which is how the integration case uses it.

--json writes the figures above as one object, and --errors-csv the per-sample errors and sigmas behind them
(t_s, then e_ and sig_ per axis of position, velocity and attitude, in m, m/s and rad): what
scripts/run_navigation_batch.py averages over seeds for the Monte Carlo NEES.

    python examples/f16_trim_ecos/compare_navigation.py --truth results/f16_truth.csv \\
        --estimate results/nav_estimate.csv --updates results/nav_updates.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)
OMEGA = 7.2921150e-5
FEET = 0.3048
DIMENSION = {"gnss_position": 3, "gnss_velocity": 3, "barometer": 1}


def ecef(lat: np.ndarray, lon: np.ndarray, h: np.ndarray) -> np.ndarray:
    n = A / np.sqrt(1.0 - E2 * np.sin(lat) ** 2)
    return np.stack([(n + h) * np.cos(lat) * np.cos(lon), (n + h) * np.cos(lat) * np.sin(lon),
                     (n * (1.0 - E2) + h) * np.sin(lat)], axis=-1)


def r_en(lat: np.ndarray, lon: np.ndarray) -> np.ndarray:
    """ECEF <- NED, columns north, east, down."""
    sl, cl, so, co = np.sin(lat), np.cos(lat), np.sin(lon), np.cos(lon)
    z = np.zeros_like(lat)
    return np.stack([np.stack([-sl * co, -so, -cl * co], -1), np.stack([-sl * so, co, -cl * so], -1),
                     np.stack([cl, z, -sl], -1)], -2)


def rz(angle: np.ndarray) -> np.ndarray:
    c, s, z, o = np.cos(angle), np.sin(angle), np.zeros_like(angle), np.ones_like(angle)
    return np.stack([np.stack([c, -s, z], -1), np.stack([s, c, z], -1), np.stack([z, z, o], -1)], -2)


def ry(angle: np.ndarray) -> np.ndarray:
    c, s, z, o = np.cos(angle), np.sin(angle), np.zeros_like(angle), np.ones_like(angle)
    return np.stack([np.stack([c, z, s], -1), np.stack([z, o, z], -1), np.stack([-s, z, c], -1)], -2)


def rx(angle: np.ndarray) -> np.ndarray:
    c, s, z, o = np.cos(angle), np.sin(angle), np.zeros_like(angle), np.ones_like(angle)
    return np.stack([np.stack([o, z, z], -1), np.stack([z, c, -s], -1), np.stack([z, s, c], -1)], -2)


def read_sidecar(path: Path) -> dict[str, str]:
    keys: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            keys[key.strip()] = value.strip()
    return keys


def read_truth(path: Path) -> dict[str, np.ndarray]:
    """Columns by plain name: 'f16::out.lat_deg[REAL]' -> 'out.lat_deg'."""
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.reader(f, skipinitialspace=True)
        header = next(reader)
        rows = [[float(v) for v in row] for row in reader if row]
    names = [h.split("::", 1)[-1].split("[", 1)[0].strip() for h in header]
    data = np.array(rows)
    return {name: data[:, i] for i, name in enumerate(names)}


def read_table(path: Path) -> tuple[list[str], list[list[str]]]:
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader)
        return header, [row for row in reader if row]


def skew_log(r: np.ndarray) -> np.ndarray:
    """The rotation vector of each 3x3 rotation, through its unit quaternion (Shepperd: the largest of w, x, y, z
    first), so it stays finite at every angle -- dividing by sin(angle) blew up near 180 deg, where a diverged
    filter on case 12 ends."""
    m = r.reshape(-1, 3, 3)
    tr = np.trace(m, axis1=-2, axis2=-1)
    d = np.stack([tr, m[:, 0, 0], m[:, 1, 1], m[:, 2, 2]], -1)
    pick = np.argmax(d, axis=-1)
    q = np.empty((len(m), 4))
    for k in range(4):
        sel = pick == k
        if not np.any(sel):
            continue
        s = m[sel]
        if k == 0:
            big = np.sqrt(1.0 + tr[sel]) * 2.0
            q[sel] = np.stack([0.25 * big, (s[:, 2, 1] - s[:, 1, 2]) / big, (s[:, 0, 2] - s[:, 2, 0]) / big,
                               (s[:, 1, 0] - s[:, 0, 1]) / big], -1)
        else:
            i, j, l = k - 1, k % 3, (k + 1) % 3
            big = np.sqrt(np.maximum(1.0 + s[:, i, i] - s[:, j, j] - s[:, l, l], 0.0)) * 2.0
            part = np.empty((len(s), 4))
            part[:, 0] = (s[:, l, j] - s[:, j, l]) / big
            part[:, 1 + i] = 0.25 * big
            part[:, 1 + j] = (s[:, j, i] + s[:, i, j]) / big
            part[:, 1 + l] = (s[:, l, i] + s[:, i, l]) / big
            q[sel] = part
    q *= np.where(q[:, :1] < 0.0, -1.0, 1.0)  # w >= 0: the shorter way round, angle in [0, pi]
    v = np.linalg.norm(q[:, 1:], axis=-1)
    angle = 2.0 * np.arctan2(v, q[:, 0])
    scale = np.where(v < 1e-12, 2.0, angle / np.maximum(v, 1e-300))
    return (q[:, 1:] * scale[:, None]).reshape(r.shape[:-1])


def truth_in_lci(truth: dict[str, np.ndarray], sidecar: dict[str, str], t: np.ndarray):
    """Truth interpolated to t and mapped into the LCI frame: (R_LB, v_L, p_L)."""
    lat0 = math.radians(float(sidecar["lat0_deg"]))
    lon0 = math.radians(float(sidecar["lon0_deg"]))
    h0 = float(sidecar["alt0_ft"]) * FEET
    r_w0 = ecef(np.array(lat0), np.array(lon0), np.array(h0))
    r_wl = r_en(np.array(lat0), np.array(lon0))  # era0 = 0: ECI = ECEF at t = 0

    def at(name: str) -> np.ndarray:
        return np.interp(t, truth["time"], truth[name])

    # Angles are interpolated as they are: at 0.004 s truth steps nothing here comes near a wrap.
    lat = np.radians(at("out.lat_deg"))
    lon = np.radians(at("out.lon_deg"))
    h = at("out.alt_m")
    v_ned = np.stack([at("out.v_north_m_s"), at("out.v_east_m_s"), at("out.v_down_m_s")], -1)
    r_nb = rz(at("out.yaw_rad")) @ ry(at("out.pitch_rad")) @ rx(at("out.roll_rad"))
    r_e = ecef(lat, lon, h)
    c_en = r_en(lat, lon)
    r_we = rz(OMEGA * t)
    to_l = r_wl.T @ r_we  # (n, 3, 3): LCI <- ECEF at each t
    p_l = np.einsum("ij,nj->ni", r_wl.T, np.einsum("nij,nj->ni", r_we, r_e) - r_w0)
    v_e = np.einsum("nij,nj->ni", c_en, v_ned) + np.cross(np.array([0.0, 0.0, OMEGA]), r_e)
    v_l = np.einsum("nij,nj->ni", to_l, v_e)
    r_lb = to_l @ c_en @ r_nb
    return r_lb, v_l, p_l


def block_stats(name: str, error: np.ndarray, sigma: np.ndarray, unit: str, scale: float = 1.0) -> dict[str, float]:
    z = error / sigma
    norm = np.linalg.norm(error, axis=1)
    stats = {
        "rms": float(np.sqrt(np.mean(norm ** 2))) * scale,
        "max": float(np.max(norm)) * scale,
        "final": float(norm[-1]) * scale,
        "z_rms": float(np.sqrt(np.mean(z ** 2))),
        "within_3sigma": float(np.mean(np.all(np.abs(z) <= 3.0, axis=1))),
        "nees": float(np.mean(np.sum(z ** 2, axis=1))),
    }
    print(f"  {name:<9} rms {stats['rms']:9.3f} {unit:<4} max {stats['max']:9.3f} {unit:<4} "
          f"final {stats['final']:9.3f} {unit:<4} | z rms {stats['z_rms']:5.2f}  "
          f"in 3 sigma {100.0 * stats['within_3sigma']:5.1f} %  NEES {stats['nees']:6.2f} (3)")
    return stats


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--truth", type=Path, required=True, help="f16_truth.csv (its .config sidecar beside it)")
    parser.add_argument("--estimate", type=Path, required=True, help="nav_estimate.csv")
    parser.add_argument("--updates", type=Path, help="nav_updates.csv")
    parser.add_argument("--skip-s", type=float, default=0.0, help="leave the first seconds out of the statistics")
    parser.add_argument("--max-position-error-m", type=float, help="fail if the position error ever exceeds this")
    parser.add_argument("--max-normalised-error", type=float,
                        help="fail if any position, velocity or attitude axis exceeds this many sigmas")
    parser.add_argument("--json", type=Path, help="write the figures as JSON here")
    parser.add_argument("--errors-csv", type=Path, help="write the per-sample errors and sigmas here")
    args = parser.parse_args()

    sidecar = read_sidecar(args.truth.with_suffix(".config"))
    truth = read_truth(args.truth)
    header, rows = read_table(args.estimate)
    est = np.array([[float(v) for v in row] for row in rows])
    col = {name: i for i, name in enumerate(header)}
    t = est[:, col["t_s"]]
    keep = (t >= truth["time"][0] + args.skip_s) & (t <= truth["time"][-1])
    if not np.any(keep):
        print("no estimate inside the truth log's time span", file=sys.stderr)
        return 1
    est, t = est[keep], t[keep]

    r_true, v_true, p_true = truth_in_lci(truth, sidecar, t)
    r_est = est[:, [col[f"r{i}{j}"] for i in range(3) for j in range(3)]].reshape(-1, 3, 3)
    v_est = est[:, [col[f"v_{a}_m_s"] for a in "xyz"]]
    p_est = est[:, [col[f"p_{a}_m"] for a in "xyz"]]
    phi = skew_log(r_est @ np.transpose(r_true, (0, 2, 1)))

    def sig(prefix: str, unit: str) -> np.ndarray:
        return est[:, [col[f"sig_{prefix}_{a}_{unit}"] for a in "xyz"]]

    print(f"navigation estimate vs truth, {t[0]:.2f} s to {t[-1]:.2f} s, {len(t)} IMU samples "
          f"(frame origin {sidecar['lat0_deg']} / {sidecar['lon0_deg']} deg, {sidecar['alt0_ft']} ft)")
    report = {
        "position": block_stats("position", p_est - p_true, sig("p", "m"), "m"),
        "velocity": block_stats("velocity", v_est - v_true, sig("v", "m_s"), "m/s"),
        "attitude": block_stats("attitude", phi, sig("att", "rad"), "deg", 180.0 / math.pi),
    }
    report["t_first_s"], report["t_last_s"], report["samples"] = float(t[0]), float(t[-1]), int(len(t))
    for name, cols in (("gyro bias", "bg"), ("accel bias", "ba")):
        unit = "rad_s" if cols == "bg" else "m_s2"
        final = est[-1, [col[f"{cols}_{a}_{unit}"] for a in "xyz"]]
        sigma = est[-1, [col[f"sig_{cols}_{a}_{unit}"] for a in "xyz"]]
        print(f"  {name:<10} final {np.array2string(final, precision=5)}  sigma {np.array2string(sigma, precision=5)}")
        report[f"{cols}_final"], report[f"{cols}_sigma_final"] = final.tolist(), sigma.tolist()
    print(f"  baro bias  final {est[-1, col['b_baro_m']]:.3f} m  sigma {est[-1, col['sig_b_baro_m']]:.3f} m")
    report["b_baro_final_m"] = float(est[-1, col["b_baro_m"]])
    report["sig_b_baro_final_m"] = float(est[-1, col["sig_b_baro_m"]])

    if args.errors_csv is not None:
        blocks = (("p", p_est - p_true, sig("p", "m")), ("v", v_est - v_true, sig("v", "m_s")),
                  ("att", phi, sig("att", "rad")))
        names = ["t_s"] + [f"{kind}_{prefix}_{a}" for prefix, _, _ in blocks for kind in ("e", "sig") for a in "xyz"]
        table = np.column_stack([t] + [part for _, error, sigma in blocks for part in (error, sigma)])
        args.errors_csv.parent.mkdir(parents=True, exist_ok=True)
        np.savetxt(args.errors_csv, table, delimiter=",", header=",".join(names), comments="", fmt="%.10g")

    if args.updates is not None:
        uheader, urows = read_table(args.updates)
        u = {name: i for i, name in enumerate(uheader)}
        for kind, dim in DIMENSION.items():
            nis = [float(r[u["nis"]]) for r in urows if r[u["kind"]] == kind and r[u["applied"]] == "1"]
            refused = sum(1 for r in urows if r[u["kind"]] == kind and r[u["applied"]] != "1")
            if nis:
                report.setdefault("nis", {})[kind] = {"updates": len(nis), "mean": float(np.mean(nis)),
                                                      "refused": refused}
                print(f"  NIS {kind:<13} {len(nis):6d} updates  mean {np.mean(nis):6.2f} (expected {dim})  "
                      f"{refused} refused")
        delays = [float(r[u["applied_at_s"]]) - float(r[u["t_s"]]) for r in urows if r[u["kind"]].startswith("gnss")]
        replayed = [int(r[u["replayed_intervals"]]) for r in urows if r[u["kind"]].startswith("gnss")]
        if delays:
            print(f"  GNSS delay   mean {np.mean(delays):.3f} s  max {np.max(delays):.3f} s; "
                  f"{sum(1 for n in replayed if n > 0)} of {len(replayed)} applied by rewind")

    failures = []
    if args.max_position_error_m is not None and report["position"]["max"] > args.max_position_error_m:
        failures.append(f"position error {report['position']['max']:.2f} m > {args.max_position_error_m} m")
    if args.max_normalised_error is not None:
        for name, error, sigma in (("position", p_est - p_true, sig("p", "m")),
                                   ("velocity", v_est - v_true, sig("v", "m_s")),
                                   ("attitude", phi, sig("att", "rad"))):
            worst = float(np.max(np.abs(error / sigma)))
            if worst > args.max_normalised_error:
                failures.append(f"{name} error reached {worst:.1f} sigma > {args.max_normalised_error}")
    for failure in failures:
        print(f"FAIL: {failure}")
    if args.json is not None:
        report["failures"] = failures
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
