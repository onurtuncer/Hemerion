#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Hemerion's sensor chain as one object: truth in, decoded samples and the navigation estimate out.

Loads the IMU, BMP390, GPS and (optionally) MMC5983MA sensor FMUs and the GNC FMU with FMPy, and steps them in the order the GNC FMU needs:
the parts first, then the board that reads them. The decoded samples are the outputs of the PX4 measurement contract
(interfaces/px4_measurement_v1.json).

Used by f16_px4.py and by tests/fmu/test_px4_measurement_outputs.py. Needs `pip install fmpy`.
"""
import json
import os
import shutil
import socket
from pathlib import Path

from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave

STEP_S = 0.004  # the one IMU, filter and co-simulation rate: 250 Hz (ADR-0001)
GNSS_STEPS = 25  # 10 Hz
CONTRACT = Path(__file__).resolve().parents[2] / "interfaces" / "px4_measurement_v1.json"

# The densities agreed in TODO-sensor-fusion.md. The IMU FMU ignores its per-sample noise when a density is set.
REALISTIC_IMU = {"accel_noise_density_mps2_sqrt_hz": 5e-3, "gyro_noise_density_rad_s_sqrt_hz": 2e-4}

TRUTH_TO_IMU = {"f_x_mps2": "f_x", "f_y_mps2": "f_y", "f_z_mps2": "f_z",
                "p_rad_s": "p", "q_rad_s": "q", "r_rad_s": "r"}
TRUTH_TO_BARO = {"h_m": "alt_m", "p_Pa": "p_pa", "T_degC": "temp_c"}
TRUTH_TO_GPS = {"latitude_deg": "lat_deg", "longitude_deg": "lon_deg", "altitude_m": "alt_m",
                "v_north_mps": "v_north", "v_east_mps": "v_east", "v_down_mps": "v_down"}
TRUTH_TO_MAG = {"b_x_ut": "b_x", "b_y_ut": "b_y", "b_z_ut": "b_z"}
TRUTH_TO_INIT = {"init_lat_deg": "lat_deg", "init_lon_deg": "lon_deg", "init_alt_m": "alt_m",
                 "init_v_north_m_s": "v_north", "init_v_east_m_s": "v_east", "init_v_down_m_s": "v_down",
                 "init_yaw_rad": "yaw", "init_pitch_rad": "pitch", "init_roll_rad": "roll"}


class Fmu:
    """An FMI 2.0 co-simulation FMU addressed by variable name."""

    def __init__(self, path, parameters=None):
        description = read_model_description(str(path))
        self.variables = {v.name: v for v in description.modelVariables}
        self.folder = extract(str(path))
        self.slave = FMU2Slave(guid=description.guid, unzipDirectory=self.folder,
                               modelIdentifier=description.coSimulation.modelIdentifier, instanceName=Path(path).stem)
        self.slave.instantiate()
        self.slave.setupExperiment(startTime=0.0)
        self.slave.enterInitializationMode()
        self.set(parameters or {})

    def set(self, values):
        for name, value in values.items():
            variable = self.variables[name]
            if variable.type == "Integer":
                self.slave.setInteger([variable.valueReference], [int(value)])
            elif variable.type == "Boolean":
                self.slave.setBoolean([variable.valueReference], [bool(value)])
            else:
                self.slave.setReal([variable.valueReference], [float(value)])

    def reader(self, names):
        """A function returning {name: value} for `names`; the references are looked up once."""
        real = [n for n in names if self.variables[n].type == "Real"]
        whole = [n for n in names if self.variables[n].type == "Integer"]
        real_refs = [self.variables[n].valueReference for n in real]
        whole_refs = [self.variables[n].valueReference for n in whole]

        def read():
            values = dict(zip(real, self.slave.getReal(real_refs))) if real else {}
            if whole:
                values.update(zip(whole, self.slave.getInteger(whole_refs)))
            return values

        return read

    def close(self):
        self.slave.terminate()
        self.slave.freeInstance()
        shutil.rmtree(self.folder, ignore_errors=True)


def free_udp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class SensorChain:
    """The parts and the board, stepped at one rate.

    `truth` is a dict: lat_deg, lon_deg, alt_m, v_north, v_east, v_down, yaw, pitch, roll, f_x, f_y, f_z, p, q, r,
    p_pa, temp_c (SI units and radians; specific force and rates in body axes, forward-right-down).

    The magnetometer joins with `mag`, a dict of its FMU's parameters (may be empty); `truth` then also needs b_x, b_y,
    b_z, the magnetic field in body axes [uT]. Without it the mag channel is left out of the decoded samples.
    """

    def __init__(self, fmus, truth, seed=1, step_s=STEP_S, gnss_steps=GNSS_STEPS, imu=None, baro=None, gps=None,
                 gnc=None, ports=None, mag=None):
        fmus = Path(fmus)
        contract = json.loads(CONTRACT.read_text(encoding="utf-8"))
        self.step_s, self.gnss_steps, self.steps = step_s, gnss_steps, 0
        # Names of this run's own, so that two runs on one machine do not read each other's parts.
        port = free_udp_port()
        os.environ["HEMERION_IMU_FMU_SPI_BUS"] = f"hemerion_imu_spi_{port}"
        os.environ["HEMERION_BMP390_FMU_I2C_BUS"] = f"hemerion_bmp390_i2c_{port}"
        os.environ["HEMERION_MMC5983MA_FMU_I2C_BUS"] = f"hemerion_mmc5983ma_i2c_{port}"
        os.environ["HEMERION_GPS_FMU_UDP_PORT"] = str(port)

        self.models = []
        try:
            # Each part holds its first step until the board has programmed it.
            hold = {"bring_up_timeout_s": 10.0}
            self.imu = self._add(fmus / "hemerion_imu_fmu.fmu",
                                 {"sample_rate_hz": 1.0 / step_s, "seed": 10 * seed + 1} | hold | (imu or {}))
            self.baro = self._add(fmus / "hemerion_bmp390_fmu.fmu", {"seed": 10 * seed + 2} | hold | (baro or {}))
            self.gps = self._add(fmus / "hemerion_gps_fmu.fmu", {"seed": 10 * seed + 3} | (gps or {}))
            self.mag = None
            if mag is not None:
                self.mag = self._add(fmus / "hemerion_mmc5983ma_fmu.fmu", {"seed": 10 * seed + 4} | hold | mag)
                self._set_field(truth)  # the bring-up measures it
                # step() gives the part the field at the end of the step, so a reading is not older than that.
                gnc = {"use_magnetometer": 1, "mag_latency_s": 0.0} | (gnc or {})
            self.gnc = self._add(fmus / "hemerion_gnc_fmu.fmu",
                                 {"lat0_deg": truth["lat_deg"], "lon0_deg": truth["lon_deg"],
                                  "alt0_m": truth["alt_m"], "fix_period_s": step_s * gnss_steps,
                                  "gps_port": port} | (gnc or {}))
            for model in self.models:  # the parts create their buses here, then the board attaches to them
                model.slave.exitInitializationMode()
        except BaseException:
            self.close()
            raise
        self.gnc.set({name: truth[key] for name, key in TRUTH_TO_INIT.items()})
        present = [p["name"] for p in contract["ports"] if p["name"] in self.gnc.variables
                   and (p["channel"] != "mag" or self.mag is not None)]
        self.read_measurements = self.gnc.reader(present if ports is None else ports)

    def _add(self, path, parameters):
        self.models.append(Fmu(path, parameters))
        return self.models[-1]

    def _set_field(self, truth):
        self.mag.set({name: truth[key] for name, key in TRUTH_TO_MAG.items()})

    def step(self, truth, truth_at_start=None):
        """Advances every model by one step and returns the newest decoded samples.

        The IMU, the barometer and the magnetometer measure within the step and get `truth`. A GNSS epoch is valid at the
        start of the step it is sent in, so the receiver gets `truth_at_start` if the caller has it.
        """
        t = self.steps * self.step_s
        self.imu.set({name: truth[key] for name, key in TRUTH_TO_IMU.items()})
        self.imu.slave.doStep(t, self.step_s)
        self.baro.set({name: truth[key] for name, key in TRUTH_TO_BARO.items()})
        self.baro.slave.doStep(t, self.step_s)
        if self.steps % self.gnss_steps == 0:  # the GPS FMU sends one NAV-PVT per step of its own
            self.gps.set({name: (truth_at_start or truth)[key] for name, key in TRUTH_TO_GPS.items()})
            self.gps.slave.doStep(t, self.step_s * self.gnss_steps)
        if self.mag is not None:
            self._set_field(truth)
            self.mag.slave.doStep(t, self.step_s)
        self.gnc.slave.doStep(t, self.step_s)
        self.steps += 1
        return self.read_measurements()

    def close(self):
        while self.models:
            self.models.pop().close()
