#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Flies Aetherion's F-16 with PX4 on Hemerion's sensors through aetherion_px4_bridge.

Puts the sensor FMUs of hemerion_sensors.json into Aetherion's F-16 profile and hands it to Aetherion's fly.py. The
plant, the actuators, the scenarios and the limits stay Aetherion's.

    python3 fly_bridge.py --aetherion ../Aetherion --bridge ../Aetherion/build/tools/px4_bridge/aetherion_px4_bridge \
        --fmus ../Aetherion/build/models/fmi2 --hemerion-fmus build/fmu-native/fmus/fmi2 \
        --px4 ../PX4-Autopilot/build/px4_sitl_default --scenario 1e-2

See doc/how-to/fly_f16_with_px4_bridge.rst. For the comparison of Hemerion's filter with PX4's, use f16_px4.py.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / "scripts")]
import check_aetherion_interfaces  # noqa: E402
from sensor_chain import free_udp_port  # noqa: E402

SEED_OFFSETS = {"imu": 1, "baro": 2, "gps": 3, "mag": 4}  # as sensor_chain.py numbers them


def profile(base, sensors, fmus, seed, gps_port):
    """Aetherion's profile `base` with Hemerion's `sensors` in it; every seed of the run follows from `seed`."""
    out = json.loads(json.dumps(base))
    out["name"] = base["name"] + "_hemerion"
    out["sensors"] |= json.loads(json.dumps(sensors)) | {"seed": seed}
    for fmu in out["sensors"]["fmus"]:
        fmu["fmu"] = str(Path(fmus).resolve() / fmu["fmu"])
        parameters = fmu.setdefault("parameters", {})
        if fmu["name"] in SEED_OFFSETS:
            parameters["seed"] = 10 * seed + SEED_OFFSETS[fmu["name"]]
        if fmu["name"] == "gnc":
            parameters |= {"gps_port": gps_port, "mag_date_year": base["sensors"]["date"]}
    for scenario in out["scenarios"].values():
        if "turb.seed" in scenario.get("plant", {}):
            scenario["plant"]["turb.seed"] = seed
    return out


def bus_names(gps_port):
    """Names of this run's own, so that two runs on one machine do not read each other's parts."""
    return {"HEMERION_IMU_FMU_SPI_BUS": f"hemerion_imu_spi_{gps_port}",
            "HEMERION_BMP390_FMU_I2C_BUS": f"hemerion_bmp390_i2c_{gps_port}",
            "HEMERION_MMC5983MA_FMU_I2C_BUS": f"hemerion_mmc5983ma_i2c_{gps_port}",
            "HEMERION_GPS_FMU_UDP_PORT": str(gps_port)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--aetherion", type=Path, required=True, help="Aetherion checkout, for fly.py and the F-16 profile")
    ap.add_argument("--bridge", required=True, help="the aetherion_px4_bridge program")
    ap.add_argument("--fmus", required=True, help="directory with Aetherion's FMUs")
    ap.add_argument("--hemerion-fmus", required=True, help="directory with Hemerion's fmi2 .fmu files")
    ap.add_argument("--px4", required=True, help="PX4 build directory, e.g. build/px4_sitl_default")
    ap.add_argument("--scenario", default="calm", help="a scenario of Aetherion's F-16 profile")
    ap.add_argument("--seed", type=int, default=1, help="of the turbulence and of every sensor")
    ap.add_argument("--duration", type=float, default=200.0, help="simulated time [s]")
    ap.add_argument("--speed", choices=("realtime", "max"), default="realtime")
    ap.add_argument("--instance", type=int, default=0, help="for several flights at once")
    ap.add_argument("--out", type=Path, default=Path("px4-bridge-run"))
    a = ap.parse_args()

    if problems := check_aetherion_interfaces.check(ROOT, a.aetherion):
        raise SystemExit("\n".join(problems))
    a.out.mkdir(parents=True, exist_ok=True)
    tools = a.aetherion / "tools" / "px4_bridge"
    port = free_udp_port()
    flown = profile(json.loads((tools / "profiles" / "f16.json").read_text(encoding="utf-8")),
                    json.loads((HERE / "hemerion_sensors.json").read_text(encoding="utf-8")), a.hemerion_fmus, a.seed, port)
    (a.out / "profile.json").write_text(json.dumps(flown, indent=2), encoding="utf-8")
    return subprocess.call(
        [sys.executable, str(tools / "fly.py"), "--px4", a.px4, "--bridge", a.bridge, "--fmus", a.fmus, "--profile",
         str(a.out / "profile.json"), "--scenario", a.scenario, "--duration", str(a.duration), "--speed", a.speed,
         "--instance", str(a.instance), "--log", str(a.out / "bridge.csv"), "--px4-log", str(a.out / "px4.log"), "--ulog",
         str(a.out / "px4.ulg")], env=os.environ | bus_names(port))


if __name__ == "__main__":
    sys.exit(main())
