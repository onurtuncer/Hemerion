#!/usr/bin/env python3
# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
"""A seeded Monte Carlo batch of the flight computer as an FMU (sensor fusion step 10).

Flies one NESC check-case through its host with --gnc once per seed -- f16_trim_cosim for 11 and 12,
examples/f16_autopilot_ecos's f16_autopilot_cosim for 13.1 to 13.4 -- at the sensor-fusion baseline (IMU
250 Hz, GNSS 10 Hz, --step 0.004) and unpaced (--rtf 0: gnc.fmu runs in lockstep, so the result is a function
of the seed alone and pacing would only cost wall time). Seed N is the host's --seed N -- each sensor's seed is
hashed from it -- and, with turbulence on, --turbulence-seed N: step7-log-batch.yml's convention, so one
integer names the whole realisation and the same seed in both batches is the same flight.

Per seed, in --out/case<case>-seed<N>/:

  results/           the host's logs: f16_truth.csv and its .config sidecar, nav_estimate.csv,
                     nav_summary.txt (the GNC FMU's counters and NIS means), the sensor logs
  cosim.log          the host's console
  nav_compare.txt    examples/f16_trim_ecos/compare_navigation.py against the truth, with
  nav_compare.json   its figures and
  nav_errors.csv     the per-sample errors and sigmas the aggregation averages
  run.json           case, seed, command line, exit status, wall time

then scripts/aggregate_navigation_batch.py writes the table over the seeds into --out (summary.md,
summary.csv, anees.csv). The runs go one after another: the GPS FMU sends to a fixed UDP port, so two
co-simulations on one host would hear each other's receiver (and share the default shared-memory bus
names).

Exit status 0 when every seed ran and compared, 1 otherwise (the others are still flown and aggregated).

    python scripts/run_navigation_batch.py --bin build/examples-native/examples/f16_trim_ecos \\
        --case 11 --seeds 1-20 --stop 200 --turbulence 8 --out results/mc-case11
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
COMPARE = HERE.parent / "examples" / "f16_trim_ecos" / "compare_navigation.py"
AGGREGATE = HERE / "aggregate_navigation_batch.py"
# The reference windows, as scripts/run_integration_case.py's CASES, and the host that flies each case.
# "11-outage" is case 11 without a fix from OUTAGE_START_S to the end: GNSS lost in flight.
CASES = {"11": 200.0, "11-outage": 200.0, "12": 200.0, "13.1": 60.0, "13.2": 60.0, "13.3": 240.0, "13.4": 240.0}
OUTAGE_START_S = 60.0
HOSTS = {"11": "f16_trim_cosim", "11-outage": "f16_trim_cosim", "12": "f16_trim_cosim", "13.1": "f16_autopilot_cosim",
         "13.2": "f16_autopilot_cosim", "13.3": "f16_autopilot_cosim", "13.4": "f16_autopilot_cosim"}


def parse_seeds(text: str) -> list[int]:
    """'1-20' or '1,3,5-8': positive, rising ranges, no repeats."""
    seeds: list[int] = []
    for item in text.replace(" ", "").split(","):
        match = re.fullmatch(r"(\d+)(?:-(\d+))?", item)
        if not match:
            raise argparse.ArgumentTypeError(f"cannot read seeds {item!r}; give e.g. 1-20 or 1,3,5-8")
        first, last = int(match.group(1)), int(match.group(2) or match.group(1))
        if first < 1 or last < first or last >= 2**31:
            raise argparse.ArgumentTypeError(f"{item!r} is not a rising range of positive seeds (0 is unseeded)")
        seeds += range(first, last + 1)
    if len(set(seeds)) != len(seeds):
        raise argparse.ArgumentTypeError("a seed is listed twice")
    return seeds


def host_path(args: argparse.Namespace) -> Path:
    host = HOSTS[args.case]
    bin_dir = args.bin if host == "f16_trim_cosim" else (args.autopilot_bin or args.bin.parent / "f16_autopilot_ecos")
    for name in (host, host + ".exe"):
        if (bin_dir / name).is_file():
            return (bin_dir / name).resolve()
    raise SystemExit(f"no {host} in {bin_dir}")


def fly(host: Path, args: argparse.Namespace, seed: int, out: Path) -> bool:
    out.mkdir(parents=True, exist_ok=False)
    command = [str(host), "--gnc", "--case", args.case.removesuffix("-outage"), "--seed", str(seed), "--stop", f"{args.stop:g}",
               "--step", "0.004", "--gps-period", "0.1", "--imu-rate", "250", "--rtf", "0"]
    if args.turbulence > 0.0:
        command += ["--turbulence", f"{args.turbulence:g}", "--turbulence-seed", str(seed)]
    if args.case.endswith("-outage"):
        command += ["--gps-outage", f"{OUTAGE_START_S:g},{args.stop + 1.0:g}"]
    if args.gps_latency is not None:
        command += ["--gps-latency", f"{args.gps_latency:g}"]
    if args.feedback is not None:
        command += ["--feedback", args.feedback]
    if args.feedback_from is not None:
        command += ["--feedback-from", args.feedback_from]
    if args.command_delay is not None:
        command += ["--command-delay", f"{args.command_delay:g}"]
    if args.gnc_mag is not None:
        command += ["--gnc-mag", f"{args.gnc_mag:g}"]
    if args.mag_soft_iron is not None:
        command += ["--mag-soft-iron", f"{args.mag_soft_iron:g}"]
    if args.mag_calibrate is not None:
        command += ["--mag-calibrate", f"{args.mag_calibrate:g}"]
    if args.gnc_replay is not None:
        command += ["--gnc-replay", str(args.gnc_replay)]
    meta: dict[str, object] = {"case": args.case, "seed": seed, "stop_s": args.stop, "turbulence": args.turbulence,
                               "command": command}
    start = time.monotonic()
    try:
        with (out / "cosim.log").open("w", encoding="utf-8") as log:
            meta["exit_code"] = subprocess.run(command, cwd=out, stdout=log, stderr=subprocess.STDOUT,
                                               timeout=args.timeout_s, check=False).returncode
    except subprocess.TimeoutExpired:
        meta["exit_code"] = "timeout"
    meta["wall_s"] = round(time.monotonic() - start, 1)

    results = out / "results"
    if (results / "nav_estimate.csv").is_file() and (results / "f16_truth.csv").is_file():
        compare = [sys.executable, str(COMPARE), "--truth", str(results / "f16_truth.csv"),
                   "--estimate", str(results / "nav_estimate.csv"), "--json", str(out / "nav_compare.json"),
                   "--errors-csv", str(out / "nav_errors.csv")]
        with (out / "nav_compare.txt").open("w", encoding="utf-8") as log:
            meta["compare_exit_code"] = subprocess.run(compare, stdout=log, stderr=subprocess.STDOUT,
                                                       check=False).returncode
    else:
        meta["compare_exit_code"] = None
    (out / "run.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    ok = meta["exit_code"] == 0 and meta["compare_exit_code"] == 0
    print(f"case {args.case} seed {seed}: {'ok' if ok else 'FAILED'} (cosim {meta['exit_code']}, compare "
          f"{meta['compare_exit_code']}, {meta['wall_s']} s)", flush=True)
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bin", type=Path, required=True, help="the directory holding f16_trim_cosim")
    parser.add_argument("--autopilot-bin", type=Path,
                        help="the directory holding f16_autopilot_cosim (default: ../f16_autopilot_ecos from --bin)")
    parser.add_argument("--case", choices=list(CASES), default="11", help="NESC check-case (default 11)")
    parser.add_argument("--seeds", type=parse_seeds, default=parse_seeds("1-20"), help="e.g. 1-20 or 1,3,5-8")
    parser.add_argument("--stop", type=float,
                        help="simulated seconds per run (default: the case's window: 200 s, 60 s for 13.1 and 13.2, "
                             "240 s for 13.3 and 13.4)")
    parser.add_argument("--turbulence", type=float, default=8.0,
                        help="MIL-F-8785C W20 [m/s], 0 for calm air (default 8, as step 7's batch)")
    parser.add_argument("--gps-latency", type=float, help="receiver latency [s], passed to the host")
    parser.add_argument("--feedback-from", choices=("valid", "start"),
                        help="13.x with --feedback nav: since when the autopilot flies on the estimate, passed to the host")
    parser.add_argument("--command-delay", type=float, help="13.x: the manoeuvre this much later [s], passed to the host")
    parser.add_argument("--feedback", choices=("truth", "nav", "nav-inertial"),
                        help="what the autopilot flies on, passed to its host (cases 13.x)")
    parser.add_argument("--gnc-replay", type=int, help="replay budget for late fixes, passed to the host (0: at once)")
    parser.add_argument("--gnc-mag", type=float,
                        help="fuse the magnetometer with this noise per axis [uT], passed to the host (0: not used)")
    parser.add_argument("--mag-soft-iron", type=float, help="drawn soft iron, 1 sigma, passed to the host")
    parser.add_argument("--mag-calibrate", type=float,
                        help="calibrate the magnetometer with this much tilt [deg], passed to the host (0: not)")
    parser.add_argument("--timeout-s", type=float, help="per run (default max(600, 3 x stop + 300))")
    parser.add_argument("--out", type=Path, required=True, help="output directory (its seed directories must not exist)")
    args = parser.parse_args()
    args.stop = args.stop if args.stop is not None else CASES[args.case]
    if not (args.stop > 0.0 and args.turbulence >= 0.0):
        parser.error("--stop must be positive and --turbulence not negative")
    args.timeout_s = args.timeout_s or max(600.0, 3.0 * args.stop + 300.0)

    host = host_path(args)
    args.out.mkdir(parents=True, exist_ok=True)
    print(f"case {args.case}: {len(args.seeds)} seeds, {args.stop:g} s, W20 {args.turbulence:g} m/s, "
          f"host {host}", flush=True)
    results = [fly(host, args, seed, args.out / f"case{args.case}-seed{seed}") for seed in args.seeds]

    title = (f"gnc.fmu Monte Carlo: case {args.case}, {len(args.seeds)} seeds, {args.stop:g} s, "
             f"W20 {args.turbulence:g} m/s")
    aggregate = subprocess.run([sys.executable, str(AGGREGATE), str(args.out), "--title", title,
                                "--markdown", str(args.out / "summary.md"), "--csv", str(args.out / "summary.csv"),
                                "--anees-csv", str(args.out / "anees.csv")], check=False)
    if (args.out / "summary.md").is_file():
        sys.stdout.write((args.out / "summary.md").read_text(encoding="utf-8"))
    return 0 if all(results) and aggregate.returncode == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
