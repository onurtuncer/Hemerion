#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""scripts/check_px4_measurement_ports.py: a complete description passes, and each way of breaking it is caught."""
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import check_px4_measurement_ports as check  # noqa: E402

CONTRACT = json.loads(check.CONTRACT.read_text(encoding="utf-8"))
OWN = [("nav_time_s", "Real", "output")]


def description(variables):
    body = "".join(f'<ScalarVariable name="{name}" valueReference="{i}" causality="{causality}"><{kind}/>'
                   f"</ScalarVariable>" for i, (name, kind, causality) in enumerate(variables))
    return f"<fmiModelDescription><ModelVariables>{body}</ModelVariables></fmiModelDescription>"


def ports(*channels):
    return [(p["name"], p["type"], "output") for p in CONTRACT["ports"] if p["channel"] in channels]


class CheckPorts(unittest.TestCase):
    def found(self, variables):
        return check.problems(description(variables), CONTRACT)

    def test_complete_channels_pass(self):
        self.assertEqual(self.found(OWN + ports("contract", "imu", "baro", "gnss")), [])

    def test_missing_required_channel(self):
        self.assertIn("required channel imu is absent", self.found(OWN + ports("contract", "gnss")))

    def test_partial_channel(self):
        variables = [v for v in ports("contract", "imu", "baro") if v[0] != "baro_temp_c"]
        self.assertEqual(self.found(OWN + variables), ["channel baro is partial: baro_temp_c is missing"])

    def test_wrong_type(self):
        variables = [(n, "Real" if n == "imu_count" else k, c) for n, k, c in ports("contract", "imu")]
        self.assertEqual(self.found(OWN + variables), ["imu_count is not of type Integer"])

    def test_not_an_output(self):
        variables = [(n, k, "local" if n == "imu_t_s" else c) for n, k, c in ports("contract", "imu")]
        self.assertEqual(self.found(OWN + variables), ["imu_t_s is not an output"])

    def test_registered_before_own_variables(self):
        self.assertEqual(len(self.found(ports("contract", "imu") + OWN)), 1)


if __name__ == "__main__":
    unittest.main()
