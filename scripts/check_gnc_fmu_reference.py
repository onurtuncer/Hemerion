#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Checks doc/reference/gnc_fmu.rst against a packaged FMI 2.0 GNC FMU, so that the page cannot fall behind the code.

    python3 scripts/check_gnc_fmu_reference.py hemerion_gnc_fmu.fmu

Refuses: a variable of the FMU that the page does not name, a name in the page's variable tables or input list that the
FMU does not have, and a parameter default that differs. The ports of the PX4 measurement contract are left out: they
have their own page and check_px4_measurement_ports.py. Exit status 0 if there are no problems. Standard library only.
"""
import argparse
import json
import re
import sys
import xml.etree.ElementTree as ElementTree
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONTRACT = ROOT / "interfaces" / "px4_measurement_v1.json"
PAGE = ROOT / "doc" / "reference" / "gnc_fmu.rst"
# Lower-case literals on the page that are not variables of this FMU.
OTHER = {"hemerion_gnc_fmu", "bring_up_timeout_s"}


def problems(description_xml, page, contract_names):
    """The ways `page` differs from `description_xml`, as text."""
    variables = {}
    for variable in ElementTree.fromstring(description_xml).iter("ScalarVariable"):
        name, causality = variable.get("name"), variable.get("causality")
        if causality != "independent" and name not in contract_names:
            variables[name] = (causality, variable[0].get("start"))
    named = set(re.findall(r"``([a-z][a-z0-9_]*)``", page)) - OTHER
    found = [f"{name} is not on the page" for name in variables if name not in named]
    found += [f"{name} is on the page but not in the FMU" for name in sorted(named - set(variables))]

    # Parameter tables: the names in the first cell, the default in the second.
    defaults = {}
    for table in page.split(".. list-table::")[1:]:
        if "* - Parameter\n" not in table:
            continue
        for row in re.split(r"\n   \* - ", table)[2:]:
            cells = re.split(r"\n     - ", row)
            for name in re.findall(r"``([a-z][a-z0-9_]*)``", cells[0]):
                defaults[name] = cells[1].strip()
    for name, (causality, start) in variables.items():
        if causality != "parameter" or name not in named:
            continue
        stated = defaults.get(name)
        if stated is None:
            found.append(f"{name} is a parameter but has no default on the page")
            continue
        if stated == "identity":
            stated = "1" if name[-1] == name[-2] else "0"
        if float(stated) != float(start):
            found.append(f"{name}: the page gives the default {stated}, the FMU {start}")
    return found


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("fmu", type=Path)
    parser.add_argument("--page", type=Path, default=PAGE)
    args = parser.parse_args(arguments)
    with zipfile.ZipFile(args.fmu) as archive:
        description = archive.read("modelDescription.xml")
    contract = json.loads(CONTRACT.read_text(encoding="utf-8"))
    found = problems(description, args.page.read_text(encoding="utf-8"), {port["name"] for port in contract["ports"]})
    for problem in found:
        print(f"{args.page.name}: {problem}", file=sys.stderr)
    if not found:
        print(f"{args.page.name}: matches {args.fmu.name}")
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
