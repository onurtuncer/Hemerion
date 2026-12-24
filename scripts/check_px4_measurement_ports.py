#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Checks a packaged FMI 2.0 GNC FMU's model description against the PX4 measurement contract.

    python3 scripts/check_px4_measurement_ports.py hemerion_gnc_fmu.fmu

Refuses: a required channel that is missing, a channel with only some of its ports, a port of the wrong type or that is
not an output, and a contract port whose value reference precedes one of the FMU's own variables (which would mean that
the existing references moved). Exit status 0 if there are no problems. Standard library only.
"""
import argparse
import json
import sys
import xml.etree.ElementTree as ElementTree
import zipfile
from pathlib import Path

CONTRACT = Path(__file__).resolve().parents[1] / "interfaces" / "px4_measurement_v1.json"


def problems(description_xml, contract):
    """The ways `description_xml` breaks `contract`, as text."""
    found = []
    variables = {}
    for variable in ElementTree.fromstring(description_xml).iter("ScalarVariable"):
        variables[variable.get("name")] = (variable.get("causality"), int(variable.get("valueReference")),
                                           [child.tag for child in variable])
    names = {port["name"] for port in contract["ports"]}
    channels = {}
    for port in contract["ports"]:
        channels.setdefault(port["channel"], []).append(port)
    for channel, ports in channels.items():
        missing = [port["name"] for port in ports if port["name"] not in variables]
        if len(missing) == len(ports):
            if channel in contract["required_channels"]:
                found.append(f"required channel {channel} is absent")
            continue
        found += [f"channel {channel} is partial: {name} is missing" for name in missing]
        for port in ports:
            if port["name"] in variables:
                causality, _, types = variables[port["name"]]
                if causality != "output":
                    found.append(f"{port['name']} is not an output")
                if port["type"] not in types:
                    found.append(f"{port['name']} is not of type {port['type']}")
    # fmu4cpp numbers `time` and the variables in registration order.
    own = [reference for name, (_, reference, _) in variables.items() if name not in names]
    published = [reference for name, (_, reference, _) in variables.items() if name in names]
    if own and published and min(published) < max(own):
        found.append("a contract port is registered before one of the FMU's own variables: existing references moved")
    return found


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("fmu", type=Path)
    args = parser.parse_args(arguments)
    with zipfile.ZipFile(args.fmu) as archive:
        description = archive.read("modelDescription.xml")
    contract = json.loads(CONTRACT.read_text(encoding="utf-8"))
    found = problems(description, contract)
    for problem in found:
        print(f"{args.fmu.name}: {problem}", file=sys.stderr)
    if not found:
        print(f"{args.fmu.name}: PX4 measurement contract {contract['version']} holds")
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
