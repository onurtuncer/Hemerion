#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Fly Aetherion's F-16 with stock PX4 SITL on Hemerion's sensors, and score both navigation filters.

    python3 examples/f16_px4/f16_px4.py --aetherion ../Aetherion --fmus ../Aetherion/build/models/fmi2 \\
        --hemerion-fmus build/fmu-native/fmus/fmi2 --px4 ../PX4-Autopilot/build/px4_sitl_default \\
        --turbulence 1.8 --seed 1 --out px4-run

PX4 gets the IMU, barometer, GNSS and magnetometer samples that Hemerion's drivers decoded, the same ones its
NavigationFilter gets. The airspeed sensor is the Aetherion probe's ideal one: Hemerion has none yet. The flight itself, and its pass criteria, are the probe's (tools/px4_bridge/probe/px4_probe.py).

Writes to --out: truth.csv, measured.csv, hemerion.csv (Hemerion's estimate), px4.ulg and, from compare_filters.py,
comparison.txt. Needs `pip install fmpy pymavlink numpy pyulog`.
"""
import argparse
import csv
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / "scripts")]
import check_aetherion_interfaces  # noqa: E402
import compare_filters  # noqa: E402
from sensor_chain import REALISTIC_IMU, SensorChain  # noqa: E402

TRUTH = ["t_s", "armed", "lat_deg", "lon_deg", "alt_m", "yaw_rad", "pitch_rad", "roll_rad", "v_north_m_s", "v_east_m_s",
         "v_down_m_s"]
ESTIMATE = ["nav_time_s", "lat_deg", "lon_deg", "alt_m", "yaw_rad", "pitch_rad", "roll_rad", "v_north_m_s",
            "v_east_m_s", "v_down_m_s", "gnss_delay_max_s", "updates_rejected", "updates_too_old",
            "nis_mean_gnss_position", "nis_mean_gnss_velocity", "nis_mean_baro", "nis_mean_mag"]
PROBE_FIELD_YEAR = 2026.75  # the date of the probe's magnetic field, B_NED: World Magnetic Model at the start position


def chain_truth(o, probe):
    """The plant's outputs under the names SensorChain takes."""
    names = {"lat_deg": "lat_deg", "lon_deg": "lon_deg", "alt_m": "alt_m", "v_north_m_s": "v_north",
             "v_east_m_s": "v_east", "v_down_m_s": "v_down", "yaw_rad": "yaw", "pitch_rad": "pitch",
             "roll_rad": "roll", "p_rad_s": "p", "q_rad_s": "q", "r_rad_s": "r", "specificForce_x_m_s2": "f_x",
             "specificForce_y_m_s2": "f_y", "specificForce_z_m_s2": "f_z", "P_Pa": "p_pa"}
    field = 100.0 * probe.ned_to_body(o["yaw_rad"], o["pitch_rad"], o["roll_rad"]) @ probe.B_NED  # gauss to uT
    return ({new: o[old] for old, new in names.items()} | {"temp_c": o["T_K"] - 273.15}
            | dict(zip(("b_x", "b_y", "b_z"), map(float, field))))


def hemerion_sensors(probe):
    """The probe's sensor source with its IMU, barometer, GNSS and magnetometer replaced by Hemerion's sensor chain."""

    class HemerionSensors(probe.IdealSensors):
        def __init__(self, a, truth):
            super().__init__(a.seed)
            self.before = chain_truth(truth, probe)
            self.chain = SensorChain(a.hemerion_fmus, self.before, seed=a.seed, step_s=probe.DT, imu=REALISTIC_IMU,
                                     mag={}, gnc={"mag_date_year": PROBE_FIELD_YEAR})
            self.estimate = self.chain.gnc.reader(ESTIMATE)

        def measure(self, k, o):
            now = chain_truth(o, probe)
            decoded = self.chain.step(now, self.before)
            self.before = now
            self.magnetic_and_airspeed(k, k * probe.DT, o)
            self.values |= decoded
            return self.values

        def close(self):
            self.chain.close()

    return HemerionSensors


def load_probe(aetherion):
    """Aetherion's probe, once its measurement contract is known to be the one this Hemerion implements."""
    problems = check_aetherion_interfaces.check(ROOT, aetherion)
    if problems:
        raise SystemExit("\n".join(problems))
    path = aetherion / "tools" / "px4_bridge" / "probe" / "px4_probe.py"
    spec = importlib.util.spec_from_file_location("px4_probe", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    first = argparse.ArgumentParser(add_help=False)
    first.add_argument("--aetherion", type=Path)
    aetherion = first.parse_known_args()[0].aetherion
    if aetherion is None:
        raise SystemExit(__doc__)
    probe = load_probe(aetherion)
    parser = probe.arguments(__doc__)
    parser.add_argument("--aetherion", required=True, help="Aetherion checkout, for the probe and the airframe")
    parser.add_argument("--hemerion-fmus", required=True, help="directory with Hemerion's fmi2 .fmu files")
    parser.add_argument("--out", type=Path, default=Path("px4-run"))
    a = parser.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    a.ulog = a.ulog or str(a.out / "px4.ulg")

    sources = []
    make = hemerion_sensors(probe)

    def make_sensors(options, truth):
        sources.append(make(options, truth))
        return sources[0]

    contract = json.loads((ROOT / "interfaces" / "px4_measurement_v1.json").read_text(encoding="utf-8"))
    ports = [p["name"] for p in contract["ports"]]
    with (open(a.out / "truth.csv", "w", newline="", encoding="utf-8") as truth_file,
          open(a.out / "measured.csv", "w", newline="", encoding="utf-8") as measured_file,
          open(a.out / "hemerion.csv", "w", newline="", encoding="utf-8") as estimate_file):
        truth_csv = csv.writer(truth_file)
        measured_csv = csv.writer(measured_file)
        estimate_csv = csv.writer(estimate_file)
        truth_csv.writerow(TRUTH)
        measured_csv.writerow(["t_s", *ports])
        estimate_csv.writerow(ESTIMATE)

        def on_step(t, armed, o, measured):
            truth_csv.writerow([f"{t:.3f}", int(armed), *[repr(o[name]) for name in TRUTH[2:]]])
            measured_csv.writerow([f"{t:.3f}", *[measured.get(name, "") for name in ports]])
            estimate = sources[0].estimate()
            estimate_csv.writerow([estimate[name] for name in ESTIMATE])

        status = probe.fly(a, make_sensors, on_step)
    report = compare_filters.report(a.out)
    (a.out / "comparison.txt").write_text(report, encoding="utf-8")
    print(report, end="")
    return status


if __name__ == "__main__":
    sys.exit(main())
