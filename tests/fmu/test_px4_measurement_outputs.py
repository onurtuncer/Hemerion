#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""The GNC FMU's decoded samples against the truth given to the sensor FMUs (ADR-0001, acceptance).

    python3 tests/fmu/test_px4_measurement_outputs.py <directory with the fmi2 .fmu files> [simulated seconds]

With every error term at zero, each published sample must be the truth of its own step within the part's resolution
and be stamped with that step's time, and no sample may be lost at one step of 4 ms per IMU sample.
"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "examples" / "f16_px4"))
from sensor_chain import GNSS_STEPS, STEP_S, SensorChain  # noqa: E402

NO_IMU_ERRORS = {"accel_noise_mps2": 0, "gyro_noise_rad_s": 0,
                 "accel_noise_density_mps2_sqrt_hz": 0, "gyro_noise_density_rad_s_sqrt_hz": 0, "accel_bias_sigma_mps2": 0, "gyro_bias_sigma_rad_s": 0}
NO_BARO_ERRORS = {"pressure_noise_pa": 0, "temperature_noise_c": 0, "pressure_bias_sigma_pa": 0,
                  "temperature_bias_sigma_c": 0}
NO_GPS_ERRORS = {"horizontal_pos_noise_m": 0, "vertical_pos_noise_m": 0, "speed_noise_mps": 0, "course_noise_deg": 0,
                 "vertical_speed_noise_mps": 0, "doppler_north_noise_mps": 0, "doppler_east_noise_mps": 0,
                 "doppler_down_noise_mps": 0}

NO_MAG_ERRORS = {"noise_ut": 0, "hard_iron_sigma_ut": 0, "bridge_offset_sigma_ut": 0, "temperature_noise_c": 0}

STAMP_S = 1.5e-6  # stamps are whole microseconds, truncated
ACCEL_M_S2 = 0.5 * 9.80665 / 800.0 + 1e-5  # half an LSB at the default sensitivities
GYRO_RAD_S = 0.5 * math.radians(1.0 / 16.4) + 1e-6
PRESSURE_PA = 0.1  # float32 compensation from the 24-bit words; the truth moves 0.2 Pa per conversion
TEMPERATURE_C = 0.01
FIELD_UT = 0.02  # three LSB of the 18-bit words: two in the driver's bridge offset, one in the reading

FMUS = None
DURATION_S = 20.0


def truth(t):
    """Smooth, different on every axis and in every step, so that a swapped, late or repeated sample shows."""
    return {"lat_deg": 36.0 + 1.1e-3 * t, "lon_deg": -75.7 + 1.3e-3 * t, "alt_m": 3000.0 + 2.0 * t,
            "v_north": 122.0 + 0.1 * t, "v_east": 121.0 - 0.1 * t, "v_down": -2.0 + 0.05 * t,
            "yaw": 0.78, "pitch": 0.04, "roll": 0.0,
            "f_x": 1.0 + 2.0 * math.sin(3.0 * t), "f_y": 0.5 * math.cos(2.0 * t), "f_z": -9.8 + math.sin(5.0 * t),
            "p": 0.2 * math.sin(4.0 * t), "q": 0.1 * math.cos(3.0 * t), "r": -0.05 + 0.1 * math.sin(2.0 * t),
            "b_x": 21.0 + 5.0 * math.sin(2.5 * t), "b_y": -4.0 + 6.0 * math.cos(3.5 * t), "b_z": 43.0 - 3.0 * t % 7.0,
            "p_pa": 69000.0 - 10.0 * t, "temp_c": -5.0 + 0.1 * t}


class DecodedSamples(unittest.TestCase):
    def test_every_sample_is_the_truth_of_its_step(self):
        chain = SensorChain(FMUS, truth(0.0), imu=NO_IMU_ERRORS, baro=NO_BARO_ERRORS, gps=NO_GPS_ERRORS,
                            mag=NO_MAG_ERRORS)
        self.addCleanup(chain.close)
        previous = {"baro_count": 0, "baro_t_s": None, "gnss_count": 0, "mag_count": 0, "mag_t_s": 0.0}
        mag_periods = set()
        baro_periods = set()
        steps = round(DURATION_S / STEP_S)
        for k in range(steps):
            now = truth(k * STEP_S)
            m = chain.step(now)
            self.assertEqual(m["meas_contract_version"], 1)

            self.assertEqual(m["imu_count"], k + 1)
            self.assertAlmostEqual(m["imu_t_s"], (k + 1) * STEP_S, delta=STAMP_S)
            for port, key in (("imu_f_x_m_s2", "f_x"), ("imu_f_y_m_s2", "f_y"), ("imu_f_z_m_s2", "f_z")):
                self.assertAlmostEqual(m[port], now[key], delta=ACCEL_M_S2, msg=f"{port} at step {k}")
            for port, key in (("imu_p_rad_s", "p"), ("imu_q_rad_s", "q"), ("imu_r_rad_s", "r")):
                self.assertAlmostEqual(m[port], now[key], delta=GYRO_RAD_S, msg=f"{port} at step {k}")

            if m["baro_count"] != previous["baro_count"]:
                self.assertEqual(m["baro_count"], previous["baro_count"] + 1, f"barometer sample lost at step {k}")
                self.assertGreater(m["baro_t_s"], k * STEP_S - STAMP_S)
                self.assertLessEqual(m["baro_t_s"], (k + 1) * STEP_S + STAMP_S)
                self.assertAlmostEqual(m["baro_p_pa"], now["p_pa"], delta=PRESSURE_PA)
                self.assertAlmostEqual(m["baro_temp_c"], now["temp_c"], delta=TEMPERATURE_C)
                if previous["baro_t_s"] is not None:
                    baro_periods.add(round(m["baro_t_s"] - previous["baro_t_s"], 4))

            if m["mag_count"] != previous["mag_count"]:
                self.assertEqual(m["mag_count"], previous["mag_count"] + 1, f"magnetometer reading lost at step {k}")
                self.assertAlmostEqual(m["mag_t_s"], (k + 1) * STEP_S, delta=1e-9)
                for port, key in (("mag_x_ut", "b_x"), ("mag_y_ut", "b_y"), ("mag_z_ut", "b_z")):
                    self.assertAlmostEqual(m[port], now[key], delta=FIELD_UT, msg=f"{port} at step {k}")
                mag_periods.add(round(m["mag_t_s"] - previous["mag_t_s"], 4))

            if k % GNSS_STEPS == 0:
                self.assertEqual(m["gnss_count"], previous["gnss_count"] + 1, f"no epoch at step {k}")
                self.assertAlmostEqual(m["gnss_t_s"], k * STEP_S, delta=1e-9)
                self.assertEqual(m["gnss_fix_type"], 3)
                self.assertAlmostEqual(m["gnss_lat_deg"], now["lat_deg"], delta=1.1e-7)
                self.assertAlmostEqual(m["gnss_lon_deg"], now["lon_deg"], delta=1.1e-7)
                self.assertAlmostEqual(m["gnss_alt_m"], now["alt_m"], delta=2e-3)
                for port, key in (("gnss_v_north_m_s", "v_north"), ("gnss_v_east_m_s", "v_east"),
                                  ("gnss_v_down_m_s", "v_down")):
                    self.assertAlmostEqual(m[port], now[key], delta=1.1e-3, msg=f"{port} at step {k}")
            else:
                self.assertEqual(m["gnss_count"], previous["gnss_count"], f"unexpected epoch at step {k}")
            previous = m
        self.assertEqual(previous["gnss_count"], math.ceil(steps / GNSS_STEPS))
        self.assertEqual(baro_periods, {0.02}, "the BMP390 is programmed for 50 Hz")
        self.assertEqual(mag_periods, {0.02}, "the MMC5983MA is programmed for 50 Hz, from the start")

    def test_same_seed_same_samples(self):
        runs = []
        for _ in range(2):
            chain = SensorChain(FMUS, truth(0.0), seed=3, mag={})
            runs.append([chain.step(truth(k * STEP_S)) for k in range(500)])
            chain.close()
        self.assertEqual(runs[0], runs[1])

    def test_without_the_magnetometer(self):
        """The part is optional: no channel, and the FMU does not wait for it."""
        chain = SensorChain(FMUS, truth(0.0))
        self.addCleanup(chain.close)
        m = chain.step(truth(0.0))
        self.assertNotIn("mag_count", m)
        self.assertIn("baro_count", m)

    def test_calibration_corrects_only_the_filter(self):
        """The mag_cal_* parameters reach the filter; the published readings stay as decoded."""
        quiet = {"imu": NO_IMU_ERRORS, "baro": NO_BARO_ERRORS, "gps": NO_GPS_ERRORS, "mag": NO_MAG_ERRORS}
        parked = dict(truth(0.0), v_north=0.0, v_east=0.0, v_down=0.0)
        runs = {}
        for name, hard_iron in (("identity", 0.0), ("shifted", 8.0)):
            chain = SensorChain(FMUS, parked, gnc={"mag_cal_hard_iron_x_ut": hard_iron}, **quiet)
            nis = chain.gnc.reader(["nis_mean_mag", "mag_samples"])
            runs[name] = [chain.step(parked) for _ in range(25)][-1], nis()
            chain.close()
        self.assertEqual(runs["identity"][0], runs["shifted"][0])
        self.assertGreater(runs["identity"][1]["mag_samples"], 0)
        self.assertNotAlmostEqual(runs["identity"][1]["nis_mean_mag"], runs["shifted"][1]["nis_mean_mag"], places=3)

    def test_lost_fix_is_published(self):
        """Above the receiver's 80 km altitude limit there is no fix, but the epochs keep coming and say so."""
        fast = dict(truth(0.0), alt_m=90000.0)
        chain = SensorChain(FMUS, fast)
        self.addCleanup(chain.close)
        for _ in range(3 * GNSS_STEPS):
            m = chain.step(fast)
        self.assertEqual(m["gnss_count"], 3)
        self.assertEqual(m["gnss_fix_type"], 1)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    FMUS = Path(sys.argv.pop(1))
    if len(sys.argv) > 1:
        DURATION_S = float(sys.argv.pop(1))
    unittest.main()
