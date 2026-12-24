#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Checks the Aetherion interface lock (ADR-0001, "Version lock").

Always: interfaces/ holds exactly the contract file that
cmake/aetherion_interfaces.cmake pins, and its version and first Aetherion
release agree with the pin.

  --aetherion PATH   Also check an Aetherion checkout or install: it must ship
                     the same file, byte for byte.

    python scripts/check_aetherion_interfaces.py
    python scripts/check_aetherion_interfaces.py --aetherion ../Aetherion
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent


def pins(text: str) -> dict[str, str]:
    return dict(re.findall(r"^set\(HEMERION_PX4_MEASUREMENT_(\w+) (\S+)\)$", text, re.MULTILINE))


def check(repo: Path, aetherion: Path | None) -> list[str]:
    pin = pins((repo / "cmake" / "aetherion_interfaces.cmake").read_text(encoding="utf-8"))
    missing = {"VERSION", "SHA256", "SINCE_AETHERION"} - pin.keys()
    if missing:
        return [f"cmake/aetherion_interfaces.cmake: cannot read {', '.join(sorted(missing))}"]
    name = f"px4_measurement_v{pin['VERSION']}.json"
    copy = repo / "interfaces" / name
    if not copy.is_file():
        return [f"interfaces/{name} is missing"]
    errors = []
    raw = copy.read_bytes()
    if hashlib.sha256(raw).hexdigest() != pin["SHA256"]:
        errors.append(f"interfaces/{name} does not match the pinned SHA-256")
    spec = json.loads(raw)
    if str(spec["version"]) != pin["VERSION"] or spec["since_aetherion"] != pin["SINCE_AETHERION"]:
        errors.append(f"interfaces/{name} and the pin name different versions")
    if aetherion is not None:
        places = [aetherion / "interfaces" / name, aetherion / "share" / "Aetherion" / "interfaces" / name]
        found = next((p for p in places if p.is_file()), None)
        if found is None:
            errors.append(f"{aetherion} does not ship {name}; Aetherion >= {pin['SINCE_AETHERION']} is needed")
        elif found.read_bytes() != raw:
            errors.append(f"{found} differs from the contract this Hemerion implements")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--aetherion", type=Path, help="Aetherion checkout or install prefix")
    errors = check(REPO, parser.parse_args().aetherion)
    for error in errors:
        print(f"error: {error}", file=sys.stderr)
    if not errors:
        print("Aetherion interface lock: ok")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
