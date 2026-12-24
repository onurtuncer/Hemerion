#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""scripts/check_gnc_fmu_reference.py: a page that matches passes, and each way of falling behind is caught."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import check_gnc_fmu_reference as check  # noqa: E402

XML = """<fmiModelDescription><ModelVariables>
<ScalarVariable name="time" causality="independent"><Real/></ScalarVariable>
<ScalarVariable name="alt0_m" causality="parameter"><Real start="0"/></ScalarVariable>
<ScalarVariable name="gps_port" causality="parameter"><Integer start="5762"/></ScalarVariable>
<ScalarVariable name="lat_deg" causality="output"><Real/></ScalarVariable>
<ScalarVariable name="imu_count" causality="output"><Integer/></ScalarVariable>
</ModelVariables></fmiModelDescription>"""

PAGE = """
.. list-table::
   :header-rows: 1

   * - Parameter
     - Default
     - Meaning
   * - ``alt0_m``
     - 0
     - Height.
   * - ``gps_port``
     - 5762
     - Port.

``lat_deg`` is the latitude.
"""


class CheckReference(unittest.TestCase):
    def found(self, page):
        return check.problems(XML, page, {"imu_count"})

    def test_matching_page_passes(self):
        self.assertEqual(self.found(PAGE), [])

    def test_missing_variable(self):
        self.assertEqual(self.found(PAGE.replace("``lat_deg``", "It")), ["lat_deg is not on the page"])

    def test_variable_that_is_gone(self):
        self.assertEqual(self.found(PAGE + "``lon_deg``"), ["lon_deg is on the page but not in the FMU"])

    def test_wrong_default(self):
        self.assertEqual(self.found(PAGE.replace("5762", "5763")),
                         ["gps_port: the page gives the default 5763, the FMU 5762"])

    def test_parameter_without_a_default(self):
        page = PAGE.replace("   * - ``gps_port``\n     - 5762\n     - Port.\n", "") + "``gps_port``"
        self.assertEqual(self.found(page), ["gps_port is a parameter but has no default on the page"])


if __name__ == "__main__":
    unittest.main()
