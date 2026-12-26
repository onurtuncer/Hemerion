#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""The navigation filter in reversing hard turns, with a late receiver: what a spread replay costs (gnc.fmu).

    python3 scripts/fly_hard_turns.py --fmus build/fmu-native/fmus/fmi2 --seeds 1-10

No plant: the truth is a kinematic trajectory over the rotating WGS-84 Earth with J2 gravity, the filter's own model.
20 s straight, then level turns at a constant load factor that reverse every 6 s with a one-second roll. The truth goes
through the sensor FMUs and their drivers, as in the co-simulation. Each seed is flown without latency, with a late fix
replayed at once, and with the replay spread over steps; the sensor errors are the same in all three.

--scale-errors adds IMU scale-factor (0.2 %) and misalignment (1 mrad) errors, 1 sigma, which the FMU leaves out by
default. --ideal removes the sensor errors, to check the trajectory itself. Needs `pip install fmpy numpy`.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples" / "f16_px4"))
from sensor_chain import STEP_S, SensorChain  # noqa: E402

A_M, E2, GM, J2, EARTH_RATE = 6378137.0, 6.69437999014e-3, 3.986004418e14, 1.08262668e-3, 7.292115e-5
G0 = 9.80665
SPEED_M_S = 200.0
STRAIGHT_S, HOLD_S, ROLL_S = 20.0, 6.0, 1.0
ESTIMATE = ["lat_deg", "lon_deg", "alt_m", "v_north_m_s", "v_east_m_s", "v_down_m_s", "yaw_rad", "pitch_rad", "roll_rad",
            "replaying", "updates_rejected"]
NO_ERRORS = {
    "imu": {"accel_noise_mps2": 0, "gyro_noise_rad_s": 0, "accel_noise_density_mps2_sqrt_hz": 0,
            "gyro_noise_density_rad_s_sqrt_hz": 0, "accel_bias_sigma_mps2": 0, "gyro_bias_sigma_rad_s": 0},
    "baro": {"pressure_noise_pa": 0, "pressure_bias_sigma_pa": 0},
    "gps": {"horizontal_pos_noise_m": 0, "vertical_pos_noise_m": 0, "doppler_north_noise_mps": 0,
            "doppler_east_noise_mps": 0, "doppler_down_noise_mps": 0}}
SCALE_ERRORS = {"imu": {"accel_scale_sigma": 0.002, "gyro_scale_sigma": 0.002, "misalignment_sigma_rad": 0.001}}


def bank(t, limit):
    """Bank angle: level, then +limit and -limit in turn, with smooth rolls between them."""
    if t < STRAIGHT_S:
        return 0.0
    k, into = divmod(t - STRAIGHT_S, HOLD_S)
    target = limit if k % 2 == 0 else -limit
    before = 0.0 if k == 0 else -target
    s = min(into / ROLL_S, 1.0)
    return before + (target - before) * s * s * s * (10.0 + s * (6.0 * s - 15.0))


def radii(lat):
    w = 1.0 - E2 * math.sin(lat) ** 2
    return A_M * (1.0 - E2) / w**1.5, A_M / math.sqrt(w)


def ecef(lat, lon, h):
    n = radii(lat)[1]
    return np.array([(n + h) * math.cos(lat) * math.cos(lon), (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1.0 - E2) + h) * math.sin(lat)])


def ecef_from_ned(lat, lon):
    sa, ca, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return np.array([[-sa * co, -so, -ca * co], [-sa * so, co, -ca * so], [ca, 0.0, -sa]])


def ned_from_body(yaw, roll):
    cy, sy, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(roll), math.sin(roll)
    return np.array([[cy, -sy * cr, sy * sr], [sy, cy * cr, -cy * sr], [0.0, sr, cr]])


def gravitation(r):
    d2 = r @ r
    k = 1.5 * J2 * A_M**2 / d2
    z2 = 5.0 * r[2] ** 2 / d2
    return -GM / d2**1.5 * r * np.array([1.0 + k * (1.0 - z2), 1.0 + k * (1.0 - z2), 1.0 + k * (3.0 - z2)])


def rotation_vector(R):
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = 0.5 * np.linalg.norm(axis)
    return 0.5 * axis * (math.asin(min(s, 1.0)) / s if s > 1e-12 else 1.0)


def trajectory(duration_s, load_factor):
    """The truth at every step, in the names SensorChain takes."""
    limit, h, height = math.acos(1.0 / load_factor), STEP_S, 3000.0

    def rate(state, t):
        lat, _, yaw = state
        m, n = radii(lat)
        return np.array([SPEED_M_S * math.cos(yaw) / (m + height),
                         SPEED_M_S * math.sin(yaw) / ((n + height) * math.cos(lat)),
                         G0 * math.tan(bank(t, limit)) / SPEED_M_S])

    state, states = np.array([math.radians(36.0), math.radians(-75.7), math.radians(45.0)]), []
    count = round(duration_s / h) + 3
    for k in range(-1, count):  # one step either side, for the central differences; k = -1 is t = 0
        t = (k + 1) * h
        states.append(state)
        a = rate(state, t)
        b = rate(state + 0.5 * h * a, t + 0.5 * h)
        c = rate(state + 0.5 * h * b, t + 0.5 * h)
        state = state + h / 6.0 * (a + 2 * b + 2 * c + rate(state + h * c, t + h))
    poses = []
    for k, (lat, lon, yaw) in enumerate(states):
        C = ecef_from_ned(lat, lon)
        v = C @ [SPEED_M_S * math.cos(yaw), SPEED_M_S * math.sin(yaw), 0.0]
        poses.append((v, C @ ned_from_body(yaw, bank(k * h, limit))))
    earth = np.array([0.0, 0.0, EARTH_RATE])
    truth = []
    for k in range(1, len(states) - 1):
        lat, lon, yaw = states[k]
        r, (v, R) = ecef(lat, lon, height), poses[k]
        acceleration = (poses[k + 1][0] - poses[k - 1][0]) / (2 * h) + 2 * np.cross(earth, v)
        f = R.T @ (acceleration + np.cross(earth, np.cross(earth, r)) - gravitation(r))
        w = rotation_vector(poses[k - 1][1].T @ poses[k + 1][1]) / (2 * h) + R.T @ earth
        truth.append({"lat_deg": math.degrees(lat), "lon_deg": math.degrees(lon), "alt_m": height,
                      "v_north": SPEED_M_S * math.cos(yaw), "v_east": SPEED_M_S * math.sin(yaw), "v_down": 0.0,
                      "yaw": math.atan2(math.sin(yaw), math.cos(yaw)), "pitch": 0.0, "roll": bank(k * h, limit),
                      "f_x": f[0], "f_y": f[1], "f_z": f[2], "p": w[0], "q": w[1], "r": w[2],
                      "p_pa": 101325.0 * (1.0 - 2.25577e-5 * height * 6356766.0 / (6356766.0 + height)) ** 5.25588,
                      "temp_c": 15.0 - 0.0065 * height})
    return truth


def fly(fmus, truth, seed, latency_s, budget, errors):
    """Errors per step: north, east, down position [m], NED velocity [m/s], attitude angle [deg]; and `replaying`."""
    chain = SensorChain(fmus, truth[0], seed=seed, imu=errors.get("imu"), baro=errors.get("baro"),
                        gps={"latency_s": latency_s} | errors.get("gps", {}), gnc={"replay_intervals_per_step": budget})
    read = chain.gnc.reader(ESTIMATE)
    rows = []
    try:
        for before, now in zip(truth, truth[1:]):
            chain.step(now, before)
            e = read()
            m, n = radii(math.radians(now["lat_deg"]))
            lat = math.radians(now["lat_deg"])
            cp, sp = math.cos(e["pitch_rad"]), math.sin(e["pitch_rad"])
            cy, sy, cr, sr = (f(e[a]) for a in ("yaw_rad", "roll_rad") for f in (math.cos, math.sin))
            R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                          [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
            angle = np.linalg.norm(rotation_vector(ned_from_body(now["yaw"], now["roll"]).T @ R))
            rows.append([math.radians(e["lat_deg"] - now["lat_deg"]) * m,
                         math.radians(e["lon_deg"] - now["lon_deg"]) * n * math.cos(lat), now["alt_m"] - e["alt_m"],
                         e["v_north_m_s"] - now["v_north"], e["v_east_m_s"] - now["v_east"], e["v_down_m_s"],
                         math.degrees(angle), e["replaying"], e["updates_rejected"]])
        fixes = chain.read_measurements()["gnss_fix_type"]
    finally:
        chain.close()
    if fixes != 3:
        raise RuntimeError("the receiver lost its fix: the turn exceeds its dynamic model")
    return np.array(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--fmus", type=Path, required=True, help="directory with Hemerion's fmi2 .fmu files")
    parser.add_argument("--seeds", default="1-10", help="e.g. 1-10")
    parser.add_argument("--load-factor", type=float, default=4.0, help="in the turns (default 4)")
    parser.add_argument("--latency", type=float, default=0.1, help="receiver latency [s] (default 0.1)")
    parser.add_argument("--budget", type=int, default=4, help="intervals per step of the spread replay (default 4)")
    parser.add_argument("--duration", type=float, default=80.0)
    parser.add_argument("--scale-errors", action="store_true", help="add IMU scale and misalignment errors")
    parser.add_argument("--ideal", action="store_true", help="no sensor errors")
    a = parser.parse_args()
    errors = NO_ERRORS if a.ideal else SCALE_ERRORS if a.scale_errors else {}
    first, _, last = a.seeds.partition("-")
    truth = trajectory(a.duration, a.load_factor)
    start = round(STRAIGHT_S / STEP_S)
    print(f"{a.load_factor:g} g turns at {SPEED_M_S:g} m/s, latency {a.latency:g} s, from {STRAIGHT_S:g} s to "
          f"{a.duration:g} s, means over seeds {a.seeds}")
    print(f"{'':18}{'position [m]':>18}{'velocity [m/s]':>18}{'attitude [deg]':>18}")
    print(f"{'':18}" + f"{'rms':>9}{'max':>9}" * 3)
    for name, latency, budget in (("no latency", 0.0, 0), ("late, at once", a.latency, 0),
                                  (f"late, budget {a.budget}", a.latency, a.budget)):
        table = []
        for seed in range(int(first), int(last or first) + 1):
            e = fly(a.fmus, truth, seed, latency, budget, errors)[start:]
            sizes = [np.linalg.norm(e[:, :3], axis=1), np.linalg.norm(e[:, 3:6], axis=1), e[:, 6]]
            table.append([f(x) for x in sizes for f in (lambda x: math.sqrt(np.mean(x**2)), np.max)])
        print(f"{name:18}" + "".join(f"{v:9.3f}" for v in np.mean(table, axis=0)))


if __name__ == "__main__":
    main()
