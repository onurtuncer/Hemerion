#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""examples/f16_px4/hemerion_sensors.json against the packaged FMUs: a renamed port fails here, not in a flight.

    python3 tests/fmu/test_px4_bridge_profile.py <directory with the fmi2 .fmu files>
"""
import json
import sys
import unittest
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "examples" / "f16_px4"
sys.path.insert(0, str(EXAMPLE))
from fly_bridge import profile  # noqa: E402

FMUS = None
BASE = {"name": "f16", "sensors": {"date": 2026.75, "seed": 1, "channels": {}},
        "scenarios": {"calm": {}, "1e-2": {"plant": {"turb.sigma_u_mps": 1.8, "turb.seed": 1}}}}


def causalities(fmu):
    """{variable: causality} of a packaged FMU."""
    with zipfile.ZipFile(fmu) as archive:
        root = ET.fromstring(archive.read("modelDescription.xml"))
    return {v.get("name"): v.get("causality") for v in root.iter("ScalarVariable")}


class BridgeProfile(unittest.TestCase):
    def setUp(self):
        self.sensors = json.loads((EXAMPLE / "hemerion_sensors.json").read_text(encoding="utf-8"))
        self.flown = profile(BASE, self.sensors, FMUS, seed=7, gps_port=50123)

    def test_every_input_and_parameter_exists(self):
        for fmu in self.flown["sensors"]["fmus"]:
            known = causalities(fmu["fmu"])
            for name in [*fmu.get("inputs", {}), *fmu.get("initial_inputs", {})]:
                self.assertEqual(known.get(name), "input", f"{fmu['name']}: {name}")
            for name in fmu["parameters"]:
                self.assertEqual(known.get(name), "parameter", f"{fmu['name']}: {name}")

    def test_the_decoder_has_every_channel_it_is_asked_for(self):
        contract = json.loads((ROOT / "interfaces" / "px4_measurement_v1.json").read_text(encoding="utf-8"))
        decoder = next(f for f in self.flown["sensors"]["fmus"] if f["name"] == self.flown["sensors"]["decoder"])
        known = causalities(decoder["fmu"])
        channels = {c for c, source in self.flown["sensors"]["channels"].items() if source == "fmu"}
        self.assertEqual(channels, {"imu", "baro", "gnss", "mag"})
        for port in contract["ports"]:
            if port["channel"] in channels:
                self.assertEqual(known.get(port["name"]), "output", port["name"])

    def test_rates_agree(self):
        fmus = {f["name"]: f for f in self.flown["sensors"]["fmus"]}
        step_s = 1.0 / fmus["imu"]["parameters"]["sample_rate_hz"]
        self.assertAlmostEqual(fmus["gps"]["every"] * step_s, fmus["gnc"]["parameters"]["fix_period_s"])

    def test_one_seed_sets_all_and_the_base_stays(self):
        seeds = [f["parameters"]["seed"] for f in self.flown["sensors"]["fmus"] if "seed" in f["parameters"]]
        self.assertEqual(seeds, [71, 72, 73, 74])
        self.assertEqual(self.flown["scenarios"]["1e-2"]["plant"], {"turb.sigma_u_mps": 1.8, "turb.seed": 7})
        self.assertEqual(self.flown["scenarios"]["calm"], {})
        self.assertEqual(BASE["scenarios"]["1e-2"]["plant"]["turb.seed"], 1)


if __name__ == "__main__":
    FMUS = Path(sys.argv.pop(1)).resolve()
    unittest.main(verbosity=2)
