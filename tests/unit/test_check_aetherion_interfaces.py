#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""scripts/check_aetherion_interfaces.py: the lock holds, and each way to break it is caught.

    python -m unittest tests/unit/test_check_aetherion_interfaces.py
"""
from __future__ import annotations

import shutil
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts"))

import check_aetherion_interfaces as lock  # noqa: E402

CONTRACT = "px4_measurement_v1.json"


class InterfaceLock(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp)
        self.repo = self.tmp / "hemerion"
        for folder in ("cmake", "interfaces"):
            (self.repo / folder).mkdir(parents=True)
        self.pin = self.repo / "cmake" / "aetherion_interfaces.cmake"
        self.copy = self.repo / "interfaces" / CONTRACT
        shutil.copy(REPO / "cmake" / "aetherion_interfaces.cmake", self.pin)
        shutil.copy(REPO / "interfaces" / CONTRACT, self.copy)
        self.aetherion = self.tmp / "aetherion"
        self.installed = self.aetherion / "share" / "Aetherion" / "interfaces" / CONTRACT
        self.installed.parent.mkdir(parents=True)
        shutil.copy(self.copy, self.installed)

    def assert_error(self, text):
        errors = lock.check(self.repo, self.aetherion)
        self.assertTrue(any(text in e for e in errors), errors)

    def test_repository_is_locked(self):
        self.assertEqual(lock.check(REPO, None), [])

    def test_matching_install(self):
        self.assertEqual(lock.check(self.repo, self.aetherion), [])

    def test_edited_copy(self):
        self.copy.write_bytes(self.copy.read_bytes().replace(b"Pa", b"hPa", 1))
        self.assert_error("does not match the pinned SHA-256")

    def test_edited_install(self):
        self.installed.write_bytes(self.installed.read_bytes() + b"\n")
        self.assert_error("differs from the contract")

    def test_install_without_contract(self):
        self.installed.unlink()
        self.assert_error("does not ship")

    def test_wrong_first_release(self):
        self.pin.write_text(self.pin.read_text(encoding="utf-8").replace("AETHERION 0.22.0", "AETHERION 0.21.0"),
                            encoding="utf-8")
        self.assert_error("name different versions")

    def test_unreadable_pin(self):
        self.pin.write_text("", encoding="utf-8")
        self.assert_error("cannot read")


if __name__ == "__main__":
    unittest.main()
