#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""Runs the gnc_timing firmware under Renode and reports instructions per 4 ms filter step.

    cmake --preset renode-h743 && cmake --build --preset renode-h743 --target gnc_timing
    python3 scripts/run_gnc_timing.py --renode /path/to/renode

Renode counts instructions, not cycles: a Cortex-M7 needs more cycles than that for double-precision code with cache
misses. The figures compare builds and bound the time from below. For cycles, flash the same firmware to a board.

Needs Renode 1.16 or later. 1.15.3 computes vmaxnm.f64 wrongly, and every prediction of the filter fails on it.
Exit status 0 if the firmware finished and the filter worked throughout.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STEP_CYCLES = 0.004 * 480e6

SCRIPT = """$repl=@{repl}
mach create "gnc_timing"
machine LoadPlatformDescription $repl
machine LoadPlatformDescriptionFromString "dwt: Miscellaneous.DWT @ sysbus 0xE0001000 {{ frequency: 480000000 }}"
sysbus.usart3 CreateFileBackend @{uart} true
sysbus LoadELF @{elf}
sysbus.cpu PerformanceInMips 480
emulation SetGlobalQuantum "0.000002"
emulation RunFor "{seconds}"
quit
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--renode", default="renode", help="Renode executable (default: from PATH)")
    parser.add_argument("--elf", type=Path, default=ROOT / "build/renode-h743/apps/gnc_timing/gnc_timing")
    parser.add_argument("--seconds", type=float, default=4.0, help="emulated time; the firmware needs about 3 s")
    args = parser.parse_args()
    if not args.elf.is_file():
        raise SystemExit(f"{args.elf} does not exist: build the gnc_timing target first")
    with tempfile.TemporaryDirectory() as folder:
        uart, script = Path(folder) / "uart.txt", Path(folder) / "run.resc"
        script.write_text(SCRIPT.format(repl=ROOT / "sim/renode/boards/nucleo_h743zi2.repl", uart=uart,
                                        elf=args.elf.resolve(), seconds=args.seconds), encoding="utf-8")
        subprocess.run([args.renode, "--disable-xwt", "--console", "-e", f"i @{script}"], check=True,
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        text = uart.read_text(encoding="utf-8", errors="replace") if uart.is_file() else ""

    print(f"{'GNSS latency':>12} {'step':>6} {'mean':>10} {'max':>10}   share of a 4 ms step at 1 instruction per cycle")
    for latency, step, mean, largest in re.findall(
            r"TIMING latency_ms=(\d+) step=(\w+) n=\d+ min=\d+ mean=(\d+) max=(\d+)", text):
        print(f"{latency:>9} ms {step:>6} {mean:>10} {largest:>10}   {100.0 * int(largest) / STEP_CYCLES:5.1f} %")
    for line in re.findall(r"STACK .*", text):
        print(line.strip())
    bad = [line.strip() for line in re.findall(r"CHECK .*", text)
           if not re.search(r"rejected=0 too_old=0 predict_failures=0", line)]
    for line in bad:
        print(f"the filter failed: {line}", file=sys.stderr)
    if "TIMING done" not in text:
        print("the firmware did not finish; its output was:\n" + text, file=sys.stderr)
        return 1
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
