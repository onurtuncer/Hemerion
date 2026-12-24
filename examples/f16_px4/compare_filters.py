#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Hemerion's NavigationFilter and PX4's EKF2 against the same truth, from one f16_px4.py run.

    python3 examples/f16_px4/compare_filters.py px4-run

Compares after PX4 has armed, when both filters have settled. Errors are RMS. The two are not on equal terms:
Hemerion's filter starts from the true state and has no airspeed sensor; PX4's aligns itself and has an ideal one. Both
get Hemerion's magnetometer. Needs numpy and pyulog.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

SETTLE_S = 10.0  # after arming
EARTH_M = 6371000.0


def wrap(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def errors(t, estimate, truth):
    """RMS errors of `estimate` (columns by name, at times `t`) against the interpolated truth, along and across track."""
    def at(name):
        values = np.unwrap(truth[name]) if name == "yaw_rad" else truth[name]
        return np.interp(t, truth["t_s"], values)

    north = np.radians(estimate["lat_deg"] - at("lat_deg")) * EARTH_M
    east = np.radians(estimate["lon_deg"] - at("lon_deg")) * EARTH_M * np.cos(np.radians(at("lat_deg")))
    vn, ve = at("v_north_m_s"), at("v_east_m_s")
    speed = np.hypot(vn, ve)
    along, across = (north * vn + east * ve) / speed, (east * vn - north * ve) / speed
    velocity = [estimate[f"v_{x}_m_s"] - at(f"v_{x}_m_s") for x in ("north", "east", "down")]
    result = {"position along track [m]": along, "position across track [m]": across,
              "height [m]": estimate["alt_m"] - at("alt_m"),
              "velocity north [m/s]": velocity[0], "velocity east [m/s]": velocity[1],
              "velocity down [m/s]": velocity[2]}
    for name in ("yaw", "pitch", "roll"):
        result[f"{name} [deg]"] = np.degrees(wrap(estimate[f"{name}_rad"] - at(f"{name}_rad")))
    return result


def px4_estimate(path):
    from pyulog import ULog  # not needed to import this module

    data = {d.name: d.data for d in reversed(ULog(str(path)).data_list) if d.multi_id == 0}
    position, local, attitude = (data[n] for n in ("vehicle_global_position", "vehicle_local_position",
                                                   "vehicle_attitude"))
    t = position["timestamp_sample"] * 1e-6
    estimate = {"lat_deg": position["lat"], "lon_deg": position["lon"], "alt_m": position["alt"].astype(float)}
    for name, axis in (("v_north_m_s", "vx"), ("v_east_m_s", "vy"), ("v_down_m_s", "vz")):
        estimate[name] = np.interp(t, local["timestamp_sample"] * 1e-6, local[axis])
    w, x, y, z = (attitude[f"q[{i}]"].astype(float) for i in range(4))
    angles = {"yaw_rad": np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))),
              "pitch_rad": np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
              "roll_rad": np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))}
    for name, values in angles.items():
        estimate[name] = np.interp(t, attitude["timestamp_sample"] * 1e-6, values)
    return t, estimate


def table(path):
    values = np.genfromtxt(path, delimiter=",", names=True)
    return {name: values[name] for name in values.dtype.names}


def report(run):
    run = Path(run)
    truth = table(run / "truth.csv")
    armed = truth["t_s"][truth["armed"] == 1]
    if not len(armed):
        return "PX4 never armed: nothing to compare\n"
    begin, end = armed[0] + SETTLE_S, truth["t_s"][-1]
    own = table(run / "hemerion.csv")
    rows = {}
    for column, (t, estimate) in enumerate(((own["nav_time_s"], own), px4_estimate(run / "px4.ulg"))):
        keep = (t >= begin) & (t <= end)
        cut = {name: values[keep] for name, values in estimate.items() if len(values) == len(t)}
        for name, e in errors(t[keep], cut, truth).items():
            rows.setdefault(name, []).append((math.sqrt(np.mean(e**2)), float(np.mean(e))))
    lines = [f"Errors against truth, t = {begin:.1f} to {end:.1f} s",
             f"{'':28}{'Hemerion':>22}{'PX4 EKF2':>22}", f"{'':28}{'RMS':>11}{'mean':>11}{'RMS':>11}{'mean':>11}"]
    for name, values in rows.items():
        lines.append(f"{name:28}" + "".join(f"{v:11.3f}" for pair in values for v in pair))
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", help="the --out directory of f16_px4.py")
    sys.stdout.write(report(parser.parse_args().run))
