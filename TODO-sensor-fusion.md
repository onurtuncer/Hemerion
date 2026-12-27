# Sensor fusion — Hemerion half

Drafted 2026-10-08 against `main` at `55a95ce` and Aetherion `main` at
`9a80aac` (v0.16.0); steps 1–4 closed 2026-10-19 against Aetherion v0.18.0,
whose reference filter and replay harness (step 6) now exist and have replayed
a real Hemerion log. The Aetherion half is `TODO-sensor-fusion.md` in that
repo; the step numbers below are shared between the two files so the
cross-repo order is readable from either. This file picks up where `TODO.md`
leaves off at "Then: the EKF itself".

## Where things stand

Already built and verified here, so nobody repeats it:

- Four sensor FMUs (GPS, IMU, BMP390, MMC5983MA) with
  correlated GPS error, IMU bias walk, scale factor and misalignment, range
  selection, clock skew and jitter, GPS latency, soft and hard iron, WMM2025.
- The on-target drivers run unchanged in the host flight computer; every log
  carries `part_time_s` and `host_time_s`.
- Ecos co-simulation of NESC cases 11, 12 and 13.1 to 13.4 against Aetherion's
  plant FMUs, with `--seed`, `--wind`, `--turbulence`, `--atmosphere`.

Not built:

- `apps/gnc_flight` is a README only. `modules/gnc` holds the flight filter
  (step 9) and runs in the host flight computer's loop (step 10).
- `sim/fmi` is a `package.xml`. The working master is Ecos, in `examples/`.

## Decided (2026-10-08)

- **Ownership.** Hemerion owns everything a sensor or a target touches: the
  FMUs, drivers, timing, the fixed-size flight filter in `modules/gnc`, the
  closed-loop runs and target timing. Aetherion owns truth and the estimator
  mathematics, including the reference filter and the code generator.
- **Filter form.** Lie group EKF. The 15-state quaternion design in
  `modules/gnc/README.md` is old and not the intent.
- **The generator lives in Aetherion.** `tools/gen_ekf_jacobians.cpp` will not
  be written here. `modules/gnc` receives generated plain C plus a
  configuration hash. The no-CppAD-on-target constraint is unchanged.
- **Hemerion never composes states.** Each firmware build takes one generated
  configuration, so the dimension is a compile-time constant and every matrix
  is fixed-size. The skeleton is written against generated block offsets, not
  hard-coded indices.
- **First configuration: 16 error states.** Navigation core (9), gyro bias
  (3), accelerometer bias (3), barometer bias (1, metres of pressure altitude,
  random walk). Updates: GNSS position, GNSS velocity, barometer.
- **No magnetometer in the filter** until replay equivalence (step 9) has
  passed once. The drivers, calibration and WMM stay as they are. It passed
  2026-12-03; Onur asked for the magnetometer on 2026-12-24, see step 11.

## Decided (2026-10-19)

- **Rates (step 4): IMU 100 Hz, GNSS 10 Hz.** One strapdown propagation per
  IMU sample; covariance prediction at most that often. See step 4 below for
  the reasoning; `modules/gnc/README.md` and `apps/gnc_flight/README.md` now
  say the same.
- **Aetherion v0.18.0 is the floor** for the co-simulation examples, by
  version and not only by port: 0.17.4 corrected the rigid body's spatial
  inertia (parallel-axis term; TwoStageRocket's Iyy was short by m DXCG²) and
  its gravity-mass coupling, 0.18.0 moved the gravity wrench to the body
  origin. No port changed, so the configure-time port tests could not see it;
  `cmake/aetherion_plant_version.cmake` reads the install's version instead.

## Decided (2026-12-24)

- **One IMU rate: 250 Hz**, for the firmware, the co-simulation, the baseline
  and the PX4 bridge. GNSS stays at 10 Hz and the co-simulation step becomes
  4 ms. This supersedes the 100 Hz of 2026-10-19. Implemented: hosts, FMU
  defaults, filter history (640 snapshots), scripts, workflows, READMEs. The
  100 Hz figures below are history and are not comparable with new runs. See
  `doc/explanation/adr/0001-px4-measurement-outputs.rst`.
- [x] **The filter's state and covariance factor are double**, decided by Onur
      after the 250 Hz runs. In float32, case 11 over 20 seeds had a position
      ANEES of 413 at 250 Hz and 14.6 at 100 Hz; in double it is 2.70 at both,
      and yaw is consistent. This closes the case-11 overconfidence of the
      first batch, and supersedes "S in float32" (2026-12-03).
      `doc/explanation/gnc_navigation.rst`, "250 Hz and float32".
- [ ] Tilt is conservative at 250 Hz on case 11 only: ANEES 1.05 +- 0.14 against
      2 over 50 seeds; 1.86 on 13.3 and 2.31 on 13.4, inside the band
      (2026-12-25). Cause unknown.
- [x] The 50-seed step-10 campaign again at 250 Hz (2026-12-25, run
      51759571786): cases 11, 12, 13.3, 13.4, 200 of 200 flights. Position,
      velocity and GNSS NIS consistent wherever there is GNSS; case 12
      diverges. `doc/explanation/gnc_navigation.rst`, "Fifty seeds at 250 Hz";
      per seed in `results/sensor-fusion/step10/`.
- [ ] Read that run's `judge_navigation.py` verdict (from 10 s on, share of
      samples in the band) from its `step10-summary` artifact.
- [ ] Aetherion: golden vectors at 250 Hz. The delivered ones are one second
      of a synthetic trajectory at 100 Hz. They still test the arithmetic.

## Decided (2026-11-05)

- **Aetherion pinned at v0.18.2, `49e75b814534e6d58c9216a52df2fb7151dfd2f9`**
  (main at the merge of PR #120) for the baseline at IMU 100 Hz, GNSS 10 Hz
  and a 0.01 s step. `cmake/aetherion_plant_version.cmake` holds
  `HEMERION_AETHERION_PIN_VERSION` and `HEMERION_AETHERION_PIN_COMMIT` beside
  the 0.18.0 floor. Configure compares the install's version, and the commit
  named in the prefix's `BUILDINFO.txt`, and warns on either mismatch; the
  floor still decides refusal. Locally `AETHERION_ROOT` is
  `D:/dev/aetherion-install-0.18.2`, the clean build Aetherion's
  `TODO-sensor-fusion.md` records; the older `D:/dev/aetherion-install` has
  FMUs of unknown origin and no version file, so it is not used for baseline
  runs. `examples.log_contract_upstream` passes against that install's
  `LogContract.h`: Hemerion's names and the pinned copy in
  `tests/unit/test_log_contract.cpp` are unchanged from v0.18.0.

- **Integration gate: case 11 through EKFReplay, in CI.**
  `scripts/run_integration_case.py` flies case 11 in calm air, seed 11, 20 s,
  at IMU 100 Hz / GNSS 10 Hz / `--step 0.01` (`--rtf 1`, so the polled
  BMP390 is not starved), then checks the log headers and sidecar against the
  installed `LogContract.h`, requires finite GNSS velocity and a positive
  `sAcc` on every 3D fix (at least 150 of the 200), runs Aetherion's
  EKFReplay with `nav-baro-gnss16`, and requires exit 0 and no NaN/Inf in its
  summary, states or updates. `.github/workflows/integration.yml` builds
  Aetherion at the pinned commit (cached by commit), runs it, and uploads the
  logs, the replay output and both commits. Locally, with EKFReplay built
  from the same clean source (`D:/dev/aetherion-plant-0.18.2/build-replay`):
  199 GNSS position, 199 GNSS velocity and 185 barometer updates, second-half
  ANEES 0.46, NIS/dim 0.94 / 1.09, position RMS 0.58 m.
- **EKFReplay is Hemerion's name for Aetherion's `EkfReplay`.** The pinned
  commit still builds `EkfReplay`; the workflow builds whichever target exists
  and installs it as `bin/EKFReplay`. Renaming the target in Aetherion is a
  follow-up, and it moves the pin.
- [x] **Baseline step 1 — the pipeline — closed (2026-11-05)** by the
      post-merge integration run on `main`
      ([run 42022694154](https://github.com/onurtuncer/Hemerion/actions/runs/42022694154),
      Hemerion `a97e152`, Aetherion `49e75b8`): configure confirmed the pinned
      build, case 11 flew, EKFReplay replayed it (199 GNSS position, 199 GNSS
      velocity, 999 barometer updates) and every check passed; the
      `integration-case11` artifact holds the logs, the replay output and both
      commits. (Not the "Step 1 housekeeping" further down, which is the
      README work.)

      **What this proves: the pipeline works** — sensors to logs to contract
      to replay, from pinned sources, reproducibly in CI. **It does not prove
      estimator accuracy.** One seed and 20 s are not a consistency test, and
      the figures the run prints (second-half ANEES 0.49, position RMS
      0.64 m) are a smoke reading, not a result. The same case on Windows gave
      185 barometer updates against Linux's 999, because the polled BMP390's
      rate is the flight computer's loop rate: the run is not even
      measurement-for-measurement identical across hosts. Accuracy is
      Aetherion's step 7 (tuning and consistency over seeds) and this repo's
      step 10 (Monte Carlo over the hosts).

## Decided (2026-11-13)

- **Logs for Aetherion's step 7 come from Linux.** A local MSVC build of
  the pinned v0.18.2 (2026-11-13, branch `ci/local-pinned-baseline`) passes
  the case-11 gate, but on Windows three runs at seed 11 gave 122 / 111 /
  101 barometer updates in 20 s (Linux CI: 999), a BMP390 log with no
  sample times in common between runs, and `host_time_s` running 1.16–1.24×
  simulation time (fit residual 161–411 ms rms). GPS values are identical
  across the runs and IMU values agree at every shared `part_time_s`. So
  tuning logs are produced on Linux (CI or a Linux host) at the baseline
  settings, with the Aetherion build at the pinned commit. Windows runs stay
  usable for smoke checks and for the GPS and IMU channels only.
- [x] Hemerion task, not a blocker for step 7: the Windows `--rtf 1`
      pacing and the polled BMP390's starvation. **Fixed in part,
      2026-11-19, branch `examples/arrival-stamps`; see "Host-clock
      residual".**
      - The starvation had a Windows cause: 15.6 ms timer ticks under the
        shared-memory buses' 50 µs back-off. It is fixed. In a paired run
        that kept the plant out of it (`--rtf 0.25`), the BMP390 got 870–889
        of ~1000 conversions in 20 s, against 274–383 before.
      - The pacing drift is the plant's step cost and is still open, with
        Aetherion. It now shows in each run's sidecar (`pacing_*`) and in the
        step-7 tables (`clock_ok`).
      - Windows barometer logs change; that change was approved.
- **Licence of the generated filter C: it ships only here, under
  GPL-3.0-only.** Aetherion's generator uses CppADCodeGen, which is
  dual-licensed EPL-1.0 or GPL-3.0 and says nothing about its output.
  Rather than rely on the reading that the output is Aetherion's own work,
  the generated C and header are never published by Aetherion: not
  committed there, not installed, not in a release. They are checked in
  under `modules/gnc/src/` with this repository's banner and
  `SPDX-License-Identifier: GPL-3.0-only`, plus a line naming the generator,
  its Aetherion commit, CppADCodeGen's version and the configuration hash.
  Aetherion keeps the generator source (MIT) and the golden vectors (data).
  Step 9 checks the banner on delivery.
- **Barometer conventions.**
  - Barometer residuals in plots compare the pressure altitude, converted
    from geopotential to geometric height (R = 6 356 766 m), with geometric
    truth, as Aetherion's measurement model does.
  - Aetherion judges the filter's barometer-bias state against the sensor
    offset plus the atmosphere term. That needs `out.P_Pa` in the truth log,
    which all hosts already write; keep it there.
- [x] **First step-7 log batch on Linux (2026-11-14).**
      [Run 43482563098](https://github.com/onurtuncer/Hemerion/actions/runs/43482563098)
      flew case 11 for seeds 1–20 (W20 8, turbulence seed = seed, 200 s,
      baseline settings, plant 0.18.2): 20 of 20 passed every check.
      Every seed has 2000 GNSS position and 2000 velocity updates and
      9998–9999 barometer updates, so the Linux barometer channel's *rate*
      is reproducible (not its values run to run: see "Sampling phase"
      below, 2026-11-20). The first attempt (run 43481383124) was stopped by the
      recipe guard after Dependabot bumped `actions/cache` in
      `integration.yml` only; PR #64 matched the versions. Aetherion's
      per-block NEES over these logs is in its step 7. Arrival stamps are not
      a clock on the CI runner either: host time fits 1.30 × part time with
      307 ms rms residual (seed 1). That matters for step 10's
      delayed-measurement handling.
- [ ] **Step-7 batch for the other cases (2026-11-19).** `step7-log-batch.yml`
      now takes `cases` (11, 12, 13.1–13.4) beside `seeds`: one job per case
      and seed, each case over its reference window unless `duration_s` is
      given (11 and 12: 200 s, 13.1: 60 s, 13.3 and 13.4: 240 s), 13.x
      through `f16_autopilot_cosim`, one table per case. The runner gained
      `--case`; for case 12 its GNSS check wants every epoch logged and no 3D
      fix, since at Mach 2.01 the receiver is outside its dynamics envelope
      for the whole run and the BMP390 below its rated floor (a Windows smoke
      run at 20 s: 200 epochs, 0 fixes, 997 of 997 conversions outside the
      envelope; the replay runs on IMU and barometer alone and exits 0). The
      table leaves NIS empty for a measurement with no updates rather than
      averaging in the replay's 0. Every sensor runs at its FMU defaults; no
      receiver option is passed. To dispatch once merged:
      `gh workflow run step7-log-batch.yml --ref main -f cases=12,13.1,13.3,13.4 -f seeds=1-20 -f turbulence=8 -f max_parallel=20`.
      **The batch will be re-run after the Doppler default lands**
      (maintainer decision 2026-11-19: per-axis NED Doppler becomes the GPS
      FMU's default velocity error model). Because the batch uses the FMU
      default, the re-run is only a dispatch; case 11's batch above was flown
      on the speed/course model and is re-run with them.

## Decided (2026-11-19)

- **GNSS velocity error model: per-axis NED Doppler by default; speed/course
  kept, selectable.** Maintainer decision, implemented on branch
  `sensors/gps-doppler-velocity`.
  - The GPS FMU has a fixed integer parameter `velocity_error_model`: 0 =
    Doppler (default), 1 = speed/course, the model before this change. Any
    other value fails initialisation.
  - Doppler: independent white per-fix errors on velN, velE and velD,
    `doppler_north_noise_mps` = `doppler_east_noise_mps` = 0.05 m/s and
    `doppler_down_noise_mps` = 0.10 m/s, speed-independent. No correlated
    term for now; one would come behind its own parameter, 0 = off.
  - Speed over ground and course (NAV-PVT `gSpeed`, `headMot`) are derived
    from the noisy velN/velE, as a receiver does. Below ten horizontal sigmas
    of ground speed (0.5 m/s at the defaults) the derived course would be
    mostly noise, so there the course stays what the model gave before: truth
    plus `course_noise_deg`. A rocket on the pad keeps a steady heading.
  - `sAcc` = `accuracy_scale` × sqrt((σN² + σE² + σD²) / 3), the existing
    trace-honest convention: 0.0707 m/s at the defaults (71 mm/s on the
    wire), at any speed, where speed/course reports ~1.7 m/s at 172 m/s.
    Measured end to end on case 11 (seed 5, 20 s, Windows): velocity error
    RMS 0.051 / 0.053 / 0.108 m/s.
  - RNG: Doppler draws come from a third stream (`seed` ^ a constant). The
    main stream is drawn exactly as before under both models, so the choice
    moves no position draw (lat/lon/alt, hAcc, vAcc identical), and
    speed/course mode is bit-identical to the old model.
    `sensors.gps_noise` asserts the latter against hashes of 2ad8c56's
    output, one per standard library (MSVC STL, libstdc++). It was also
    checked directly against 2ad8c56's header over 18 000 fixes on both.
  - Examples: `--gps-velocity doppler|speed-course` on all three hosts,
    recorded in the sidecar as `gps_velocity_error_model` with the
    `gps_doppler_*` sigmas. The F-16 hosts default to `doppler` (the FMU's
    default). `rocket_gps_cosim` defaults to `speed-course`: it is Paper 1's
    case study, and a seeded run there must reproduce the published numbers.
- **Step-7 batches are to be (re)run after this lands**, including case 11 of
  2026-11-14 (run 43482563098): that batch flew the speed/course receiver,
  whose GNSS-velocity update was weak (sAcc ~1.7 m/s). The step-7 workflow
  passes no receiver option, so the re-run is only a dispatch, and the GNSS
  position errors of each seed will be the same as before.

## Done since (2026-10-19), against Aetherion's step-2/step-6 findings

- **GPS validity time.** Both flight computers stamped `nominal_time_s` =
  `fix_index` × period, one period late: fix k carries the plant state from
  the *start* of the step that emits it. Now (`fix_index` − 1) × period. Logs
  written before need −0.1 s; every plot script, and Paper 1's
  `run_statistics.py`, recognise the old convention from the intercept of
  stamp against `fix_index` and align both the same way.
- **GNSS velocity logged.** `GpsFix` carries `vel_north/east/down_mps`,
  `speed_accuracy_mps` (`sAcc`) and `ned_velocity_valid`; `UbxParser` decodes
  them; `gps_fixes.csv` appends the four columns under the names Aetherion
  proposed. velD used to be a hard-coded 0: it is now truth plus its own noise
  (0.2 m/s default) from a separate RNG stream, so every other draw of a seeded
  run is bit-identical to before (checked against `main` over 18 000 draws).
  `sAcc` is honest for an isotropic consumer: the per-axis sigma whose
  isotropic covariance has the velocity error's true trace. Note what that is
  at speed: the speed/course error model puts 1° of course noise *across*
  track, 3 m/s at 172 m/s, so the default receiver reports ~1.7 m/s and the
  velocity update is weak on the F-16 cases. A Doppler receiver's velocity
  error is per axis and speed-independent (~0.05–0.1 m/s); modelling it that
  way would change Paper 1's documented receiver, so it was a decision, not a
  fix — taken 2026-11-19, see "Decided (2026-11-19)".
- **GPS altitude datum.** `GpsFix::altitude_m` documented as ellipsoidal from
  UBX (`height`, not `hMSL`) and MSL from NMEA (the NMEA parser does not add
  the geoid separation). Only comments changed.
- **Rocket truth attitude.** `rocket_truth.csv` now logs `out.yaw_rad`,
  `out.pitch_rad`, `out.roll_rad` (ZYX Euler, singular at the 90° pitch of a
  vertical launch: a quaternion output is Aetherion's to add).
- **Rocket sidecar.** It wrote `alt0_m` where the replay requires `alt0_ft`;
  both are written now. Rocket logs could not be replayed at all before.

## Verified end to end (2026-10-19, Aetherion v0.18.0, `--rtf 1`)

Case 11 calm and with `--turbulence 8` (seed 11, 200 s), the rocket (seed
17) and 60 s of autopilot case 13.3, replayed with Aetherion's `EkfReplay`
built from v0.18.0, on the logs exactly as written (no stamp correction):

| Run / config | ANEES (nav, /9) RI / LI | NIS/dim GNSS pos | GNSS vel | position RMS |
|---|---|---|---|---|
| case 11 calm, nav-baro-gnss | 1.58 / 0.75 | 1.03 | — | 0.41 m |
| case 11 calm, nav-baro-gnss16 | 1.28 / 0.75 | 1.03 | 1.004 | 0.40 m |
| case 11 turbulence, nav-baro-gnss16 | 1.34 / 1.43 | 1.04 | 1.004 | 0.47 m |

GPS error at the stamp 2.12 m RMS (17.4 m one period either side); the
logged drawn IMU and BMP390 biases agree with the decoded streams to within
~1 standard error; the filter's barometer-bias estimate (+5.05 ± 0.23 m)
matches the drawn −44.7 Pa (+5.04 m). `nav-baro-gnss16` could not bind
before this change.

## Still open

- [x] **GNSS velocity error model.** Decided and done 2026-11-19: see
      "Decided (2026-11-19)".
- [x] **Radar altimeter rate at a fine step.** `f16_trim_cosim` steps the
      radalt FMU every base step with at least one return, so `--step 0.01`
      makes the "25 Hz" part 100 Hz (2000 returns in 20 s). Not in the
      16-state filter; fix it the way `--gps-period` was (a step-size hint
      when 1/rate is a whole number of steps), as the autopilot host does.
      **Closed 2026-11-13: removed from Hemerion by maintainer decision.**
      The radar altimeter FMU and its host wiring no longer exist, so there
      is no rate to fix.
- [ ] **Paper 1 against v0.18.0.** The rocket now flies the corrected
      dynamics: still inside the NESC envelope at every sample, but stage-2
      ignition 138.38 km (paper 138.52), stage-2 burnout 229.10 km (paper
      220.15), 249 km at 200 s (paper "236 km"), 515 m/s at t = 10.2 s (paper
      10.1). The paper's GPS, IMU and fault statistics are unaffected by the
      stamp change (`run_statistics.py` gives identical output under both
      conventions). Decide whether to re-run the paper's results on 0.18.0.
- [ ] **Host-clock residual.** Aetherion's real replay found the
      `host = offset + scale × part` fit off by 62 ms rms, 302 ms max, where a
      0.01 s sawtooth was expected. Only a cross-check today, but step 10's
      delayed-measurement handling will rely on arrival stamps.

      **Diagnosed 2026-11-19 (branch `examples/arrival-stamps`).** There are
      two causes. `scripts/fit_arrival_clock.py` fits the stamps per stream.
      - **Cause 1, every host: the plant cannot keep real time.** This is
        with Aetherion.
        - Measured inside Ecos's step on this Windows laptop, F16Plant took
          23 ms per 0.01 s step (worst 126 ms). All four sensor FMUs together
          took under 0.04 s for a 20 s run.
        - Pacing sleeps to absolute targets, so a host that cannot keep up
          falls behind for good, and the varying step cost becomes the
          residual. The stamping itself is fine.
        - In case 11 of CI run 43482563098, 11 of 20 seeds kept real time:
          scale 1.0000, residual 0.9–3.9 ms rms. The other 9 fell behind:
          scale 1.03–1.36, residual 231–471 ms rms, identical on all four
          streams, with 205–272 s of wall time for 200 s.
        - Case 13.4 (run 44537264437, seed 1): scale 1.096, 30 ms rms.
        - Hemerion cannot fix this. The plant's step cost is reported to
          Aetherion.
      - **Cause 2, Windows only: timer resolution.** The shared-memory buses
        back off with a 50 µs sleep, which Windows rounds up to a 15.6 ms
        tick. The effect on the I2C round trip:

        | 2 ms idle between transactions | Mean | p95 |
        |---|---|---|
        | 15.6 ms tick | 14–26 ms | 30 ms |
        | 1 ms timer | 2.0 ms | 4.0 ms |

        The flight computer's loop stretched to ~400 ms. GNSS datagrams
        queued for seconds, and the BMP390's single data register was
        overwritten between polls (the "starved" Windows barometer).

      **What the branch does.**
      - **Windows timer.** `examples/common/pacing.hpp`'s
        ScopedTimerResolution holds `timeBeginPeriod(1)` for the process
        lifetime in all three hosts and both flight computers; it is compiled
        out off Windows. Paired runs, case 11, seed 5, 20 s, `--rtf 0.25` so
        the plant stays out of it, before → after:
        - BMP390: 274–383 → 870–889 of ~1000.
        - Loops: 269–530 → ~4540.
        - GNSS send-to-stamp p95: 662–749 → 131–192 ms.
        - IMU send-to-stamp p95: 111–114 → 50–56 ms.

        The machine was under 36–63% load from other work.
      - **Flagging cause 1.**
        - The hosts print how far pacing fell behind and append it to the
          sidecar as optional keys: `pacing_rtf_honoured`,
          `pacing_max_lag_s`, `pacing_final_lag_s`, `pacing_late_steps`,
          `pacing_steps` and `pacing_tolerance_s`. These are not log-contract
          keys.
        - `run_integration_case.py` records the per-stream fit in the
          manifest (`clock_fit`, `clock_ok`, `clock_flags`). A run outside
          0.02 scale error or 20 ms rms gets a WARN, never a failure.
        - The step-7 tables gain `clock_scale`, `clock_rms_s`, `clock_ok`,
          `pacing_max_lag_s` and `pacing_rtf_honoured`.
        - `scripts/compare_run_values.py` checks that two runs of a seed
          logged the same values.

      **Still open.**
      - The plant's step cost (Aetherion).
      - On this laptop the stamps cannot come within bounds even at
        `--rtf 0.25`: the plant ran 3.5–4.4× slower than real time under
        load.
      - Not yet seen in CI: `clock_ok` yes on the seeds that keep up.
      - Linux value columns identical against the reference (runs
        44517640931 and 44530268940): seen *not* identical, 2026-11-20, and
        not because of this branch. See "Sampling phase".
- [x] **Sampling phase (2026-11-20, branch
      `sensors/deterministic-sample-phase`).** Seeded Linux runs did not
      reproduce their barometer, magnetometer or IMU logs. Fixed; maintainer
      approved the change in logged values.
      - **Measured.** `scripts/compare_run_values.py`, case 11, 200 s, W20 8,
        seeds 1–20: main's step-7 batch (run 44517640931; seed 5 from
        44530268940) against the same seeds from `examples/arrival-stamps`
        (run 44561642127) differed on 16 of 20 seeds (3, 14, 17 and 20
        identical). The control, two runs of `main` before that branch (run
        43482563098 at `3b85d6f` against 44517640931 at `85d3052`, compared
        with `--skip gps`), differed the same way: seed 8's `mag_y` at
        sample 10 is −18.2678, −18.2617, −18.2678. So it was there before.
        - `baro_samples.csv`: no row matched. The first conversion's
          `part_time_s` was 0.039978, 0.049987 or 0.059997 between runs, so
          the whole stream was offset by one 0.01 s step either way. Aligned
          by that shift, only 33–42 % of pressures were equal.
        - `mag_samples.csv`: ±1 row, values shifted.
        - `imu_samples.csv`: 20 000 or 20 001 rows. The difference was the
          *first* row (t = 0.01 s present or not), not the end of the run.
          Shared rows were equal.
        - `gps_fixes.csv`: identical.
      - **Cause, one for all three.** The flight computer is a separate
        process and brings the parts up on its own wall clock, while the
        co-simulation is already stepping. Which step each bring-up command
        landed in decided the rest:
        - BMP390: normal mode starts converting one period after the step
          that sees PWR_CTRL, so the step fixed the conversion phase, and so
          which plant state each conversion sampled.
        - MMC5983MA: the same for continuous mode, plus the SET/RESET pair,
          served by whichever steps were running.
        - IMU: the bring-up's FIFO reset emptied whatever had been buffered
          by then, so the t = 0.01 s sample survived or not.
      - **Fix.** The IMU, BMP390 and MMC5983MA FMUs take
        `bring_up_timeout_s` (default 0 = off, the old behaviour). Their first
        step holds on the wall clock until the part is up: CONTROL written,
        normal or forced mode, continuous mode. Simulation time then starts,
        so every bring-up command takes effect at t = 0
        (`modules/sensors/include/Hemerion/part_bring_up.h`).
        - The magnetometer answers the bring-up's triggered measurements from
          the t = 0 inputs while it holds. It restarts its seeded model at
          each software reset received before t = 0, so a probe attempt that
          timed out before the master stepped costs no noise draw.
        - The register protocol is unchanged: the parts still start converting
          when commanded, one period later. The command is simply never late.
        - New output `ready_at_start` (1/0) on each FMU. The hosts read it and
          append `bring_up_timeout_s` and `bring_up_{imu,baro,mag}_ready` to the
          sidecar; these are not log-contract keys. Like `clock_ok`, they flag
          and never fail. `run_integration_case.py` records them in the manifest
          (`bring_up_ready`, `bring_up_flags`, `bring_up_ok`) and prints a WARN
          when a part was not ready at t = 0; its exit status is unchanged.
          The step-7 tables (`aggregate_replay_summaries.py`) gain `bring_up_ok`
          and `bring_up_{imu,baro,mag}_ready`. Runs from before the change show
          these columns empty, not "no".
        - Maintainer decisions (2026-11-20): the hold is on in all three hosts,
          the rocket included, and the timeout stays at 30 s. Paper 1's TODO
          records that re-running its results with the old start needs
          `--bring-up-timeout 0`.
        - All three hosts set the parameter from `--bring-up-timeout` (default
          30 s), write the magnetic field before the first step (the bring-up
          measurements used to see zero), and restart pacing after the held
          first step.
        - The two polled parts now stay powered at the end until their last
          conversion is read (as the IMU already did), and the flight
          computers poll them once more after the IMU powers down.
        - Test: `sensors.part_bring_up` steps each device model as its FMU does
          against the on-target driver run from a second thread. It requires
          identical streams for a controller 0 ms and 60 ms late. With the hold
          disabled all three benches fail.
        - Error models, RNG streams and every other parameter are unchanged.
      - **Verified locally (Windows, 2026-11-20).** Case 11, seed 5
        (turbulence seed 5, W20 8), 20 s, baseline settings, pinned plant.
        Seven runs with the hold:
        - flight computer first (A, B, G, H);
        - host first with the flight computer 3 s late (C, I);
        - `--rtf 0.5` (D).

        A–D ran beside a clang-tidy job. Each reported every part
        `ready at t = 0` and logged the IMU from t = 0.01 s, 2000 of 2000 rows.
        - **Values.** All 21 pairs agree, value for value, on every
          conversion both runs logged:
          - `compare_run_values.py --skip baro --skip mag` reports "same
            values" (GPS, IMU, truth, sidecar; only `realtime_factor` differs
            for D);
          - the BMP390 rows over all seven runs cover exactly the 1000
            conversion times 0.02–20.00 s, each with one value;
          - the magnetometer rows hold 999 distinct readings.
        - **Control: two runs with `--bring-up-timeout 0`** (E, J), the old
          behaviour:
          - first BMP390 conversion at 0.03 and 0.21 s;
          - 402 of the 402 shared conversion times had different pressures;
          - 1188 distinct magnetometer readings;
          - J lost its first 13 IMU samples to the FIFO reset (1986 rows).
        - **Row counts are not reproducible on Windows.** The flight
          computer's poll loop still misses conversions: 989–994 of 1000 in
          A–C, 808 in D, 416–608 in G–I, when the host stepped faster than
          the loop polled. The missed rows differ run to run; the values of
          the rows that are logged do not. `compare_run_values.py` now says
          so, and Windows comparisons keep `--skip baro --skip mag`. Linux CI
          read every conversion in every earlier batch (9998–9999 of the
          9998–9999 the phase allowed), which is why the row-count claim
          above is made for Linux only.
      - **What it changes.** Barometer and magnetometer values change
        against every earlier batch, because conversions now fall on the
        0.02 s grid from t = 0 (the BMP390's first is at 0.02 s). The IMU log
        gains its t = 0.01 s row on every seed. GPS is unchanged. Step-7
        batches flown before the fix (runs 43482563098, 44517640931,
        44530268940, 44561642127, and any other-case batch flown before) are
        statistically valid but not bit-reproducible for barometer and
        magnetometer.
      - **Not yet seen on Linux.** A CI batch twice over the same seeds,
        compared with `compare_run_values.py` (no `--skip`), must report
        "same values" on every seed, with `bring_up_*_ready=1` in every
        sidecar.

## To do, in order

### Step 3 — Publish the realized error states

Done (2026-10-19). Nothing on the bus side changed, and reading a term draws
nothing, so defaults stay bit-identical.

- [x] IMU FMU: 18 diagnostic outputs — `accel_bias_{x,y,z}_mps2` and
      `gyro_bias_{x,y,z}_rad_s` (continuous: they walk), and the drawn
      `accel_scale_error_*`, `gyro_scale_error_*` (fraction), and
      `accel_misalignment_*_rad`, `gyro_misalignment_*_rad`. Each axis reads
      scale × ((I + skew(misalignment)) × truth) + bias + noise;
      `test_imu_drawn_terms_reconstruct_the_output` rebuilds the part's output
      from the published terms to the quantiser.
- [x] BMP390 FMU: `pressure_bias_pa`, `temperature_bias_c`. In pascals, as
      drawn: Aetherion's barometer state is metres of pressure altitude, so
      the conversion (dh = −dp / (ρ g) at the flight's pressure) is on the
      replay side.
- [x] Logged by all three hosts as truth columns (`with_drawn_errors()` in
      `examples/common/environment.hpp`), every step.
- Hard and soft iron: the MMC5983MA FMU draws both; `--mag-hard-iron` and
  `--mag-soft-iron` set their size. Not logged as truth columns yet.

### Step 4 — Reconcile the rates

`modules/gnc/README.md` and `apps/gnc_flight/README.md` say 500 Hz predict
and 18 Hz GPS (and a 4 kHz IMU ISR). The examples run a 100 Hz IMU and 10 Hz
GPS.

- [x] Unblock Aetherion's tuning from the rate (2026-10-08). The IMU FMU's
      white noise was a per-sample sigma, so `--imu-rate` silently changed
      the noise density. It now also takes `accel_noise_density_mps2_sqrt_hz`
      and `gyro_noise_density_rad_s_sqrt_hz`; nonzero, each sample carries
      density / sqrt(period), so the noise is the same physics at any rate.
      Defaults are 0 and bit-identical. The current defaults at 100 Hz are
      equivalent to 5e-3 m/s^2/sqrt(Hz) and 2e-4 rad/s/sqrt(Hz) (about
      0.69 deg/sqrt(h)). Aetherion tunes in continuous time against those
      densities; the rate below only changes the discretisation.
- [x] Decided (2026-10-19): **IMU 100 Hz, GNSS 10 Hz; the READMEs move, the
      examples stay.** The deciding fact is what the co-simulation can verify:
      the FMUs zero-order-hold the plant between communication points, so an
      IMU rate above 1/step repeats the held input with fresh noise — samples,
      not information — and Aetherion's replay measured that hold as a 0.055 s
      effective lag at the 0.1 s step. At `--step 0.01` the default 100 Hz IMU
      is exactly one sample per step from that step's plant state. 500 Hz
      would be 5 identical-truth samples per step, the reopened sub-step
      cadence and 5× the Monte Carlo cost, for nothing a filter can use. GNSS
      stays at 10 Hz: one NAV-PVT per 0.1 s is what every example emits and
      what the fix-index time mapping rests on, and with ~100 s of error
      correlation 18 Hz adds little independent information. A faster target
      rate (400–500 Hz with coning/sculling pre-integration from a faster ISR)
      is a later step that needs sub-step emission in the FMUs first.
- [x] Examples: `f16_trim_cosim` and `rocket_gps_cosim` take `--gps-period`
      (default 0.1) as the GPS FMU's step-size hint, as `f16_autopilot_cosim`
      already did, so `--step 0.01` no longer silently makes a 100 Hz receiver
      (which would also have put every fix stamp off by 10× unless the flight
      computer got `--fix-period 0.01`). Rejected unless it is a whole number
      of steps.
- [x] **Tell Aetherion** (its `TODO-sensor-fusion.md`, step "Rates"): design
      rates IMU 100 Hz / GNSS 10 Hz, barometer at the programmed ODR; noise
      densities 5e-3 m/s²/√Hz and 2e-4 rad/s/√Hz (the 100 Hz per-sample
      defaults, 0.05 m/s² and 0.002 rad/s); GNSS velocity now logged, with the
      caveat on `sAcc` above; `nominal_time_s` now the validity time; drawn
      errors in the truth log under the names in `drawn_error_variables()`;
      for manoeuvring cases run `--step 0.01` (the GPS stays at 10 Hz).
      Closed 2026-11-13: Aetherion's file says all of it since `c1f43de`
      (PR #119, merged to its `main` at `b3be6b7`, 2026-11-05) — "Rates"
      ticked as decided here, the 0.01 s step baseline, and its step-2 and
      step-6 Hemerion items (velocity, datum, rocket attitude, validity
      stamp, drawn errors) ticked against `be5a19a`.

### Step 2 — Log contract (shared; Aetherion holds the definition)

- [x] Done (2026-10-19). Every name Aetherion's replay binds — the three
      sensor-log headers and the five sidecar keys — is written from
      `examples/common/log_contract.hpp` by both flight computers and all
      three hosts. `tests/unit/test_log_contract.cpp` (`examples.log_contract`,
      runs in CI) pins them against a copy of Aetherion v0.18.0's
      `LogContract.h`; where an install is found,
      `examples.log_contract_upstream` checks that copy against the real
      header with `scripts/check_log_contract.py`, which also checks a finished
      run's logs (`--results`). Both were shown to fail on a renamed column, a
      renamed key and a stale pinned copy.

### Step 1 housekeeping — bring the READMEs in line

- [x] `modules/gnc/README.md`: the 16-state SE₂(3) configuration, the LCI
      frame, the generator in Aetherion, the step-4 rates, the contract test.
- [x] `apps/gnc_flight/README.md`: task rates follow step 4.

### Step 9 — `modules/gnc`

Starts when Aetherion delivers generated C and golden vectors (its step 8).

- [x] `CMakeLists.txt`, `include/`, `src/`, `test/`; the module is built
      (2026-12-03).
- [x] Generated C and header checked in under `src/` with the configuration
      hash `0x9eb76d407a6991d9` (right-invariant, `covariance=square-root`),
      GPL-3.0-only banner. **Re-delivered 2026-12-07 from Aetherion
      `eb787c2`**, the merge commit of its PR #137 (first delivered from
      the branch commit `084be34`), with the generator built from that
      commit against the pinned CppADCodeGen 2.5.0 from vcpkg. The pinned
      build reproduces the first delivery byte for byte (it had been made
      with a generator hand-built against CppADCodeGen master `bd3c44f`),
      so the only change to the C is the generator-commit line. The
      golden file moved with it: Hemerion had Aetherion `6c7c254`'s
      (equilibration); `eb787c2` adds `ad7ec0c` (rank-revealing
      `psdFactor`), and `generate_golden_vectors` from the same build
      reproduces the committed file exactly.
- [x] Filter skeleton, hand-written (`sqrt_filter.{h,cpp}`): float32,
      fixed-size, no heap, ETL (`etl::array`), square-root covariance as
      decided in Aetherion's step 7b (QR time update; Potter updates on
      whitened scalar rows, sequential, one retraction). The generated
      functions are double and are called through small double staging
      buffers: fine on the H743, soft-double on an F4 (measure before an F4
      build). Open: covariance prediction every IMU sample (no batching
      yet); `P0` and `Qd` factors are computed in double.
- [x] First consumer of `HEMERION_FLIGHT_SAFE_BEGIN/END`. It did not
      compile under GCC: `optimize("no-strict-overflow")` is not a valid GCC
      option and the `fp-contract` pragma was split over two string
      literals. Fixed in `cmake/Safety/FlightSafe.hpp` (no per-region
      `-fno-strict-overflow` on GCC). Clang ignores the GCC pragmas (warns
      under `-Wunknown-pragmas`); that was already so.
- [x] **Replay equivalence under `test-native`**: `gnc.replay_equivalence`
      replays the 155 golden records in float32 against the reference.
      Worst deviations over the 1 s run: attitude 7.7e-5, velocity 3.6e-4 m/s,
      position 6e-4 m, covariance 1e-4 relative, NIS 5e-3. The golden file
      states only float64 tolerances, so the float32 set is Hemerion's, in
      the test (2.5x margin); agree it with Aetherion. **60 s replay**
      (`generate_golden_vectors --duration 60`, 9300 records, 33 MB, not
      committed; pass the file as argv[1]): float32 stays within 0.19 sigma
      (attitude), 0.36 sigma (accel bias), 0.24 sigma (gyro bias) and 0.04
      sigma or less elsewhere of the reference's own uncertainty, and the same
      figures come out of the skeleton in double and in long double, so float32
      rounding adds about 0.01 sigma at most. The remaining difference
      was in Aetherion's square-root reference, not the skeleton: a quad
      recursion showed Aetherion's `psdFactor` dropped small Qd variances; it is
      fixed (equilibration, 2026-12-03) and the committed 1 s golden was
      regenerated. Against the corrected 60 s reference the covariance deviates
      by 2 % in float32 (0.0206, was 0.48). **Against `eb787c2`'s reference**
      (rank-revealing `psdFactor`, 2026-12-07): the 1 s figures are
      unchanged to three digits, and over 60 s float32 stays within 0.053
      sigma (attitude, gyro bias), 0.010 sigma (accel bias) and 0.007 sigma
      or less elsewhere, covariance 2.0 % relative (0.0203). The 0.36 sigma
      accel-bias gap was the reference's. Float32 tolerances for long runs
      are still to be agreed with Aetherion. The test gates the 60 s run at 0.5
      sigma and only reports the covariance deviation. `gnc.replay_refuses_wrong_hash` checks the hash gate. The test
      also checks the banner and generator marker of the generated files.

### Step 10 — Close the loop

- [x] Run the filter inside `f16_flight_computer`, fed by the drivers it
      already runs (2026-12-07, `--nav-config <truth .config>`). The flight
      side of the measurement preprocessing is in `modules/gnc`
      (`geodesy.h`, `lci_frame.h`: LCI frame, GNSS position and velocity
      with their covariances, pressure altitude, initial state, P0 from
      physical sigmas), fixed-size and heap-free, and `gnc.conversions` holds
      it to values printed by Aetherion `eb787c2` (frame, GNSS, NED->LCI to
      1e-14, pressure altitude to 1e-8 m, P0 to float32 rounding).
      **Delayed measurements: rewind and replay** (`navigation_filter.h`).
      Measurements go in by validity time -- GNSS at its epoch time, the
      barometer at SENSORTIME unwrapped against the IMU -- and one that
      arrives after the filter has passed it restores the snapshot before it
      and re-runs the IMU intervals since, so the estimate is the in-order
      one whatever the arrival order (`gnc.navigation_filter`: bit-identical
      to on-time delivery). Ordering is the replay harness's: trapezoidal IMU
      intervals, a measurement splits its interval, position before velocity.
      Window 256 IMU samples (2.55 s at 100 Hz); older measurements are
      refused and counted. Arrival stamps are not used to time anything:
      they measure the delay (`nav_updates.csv`, `applied_at_s - t_s`).
      **Initial state: handed over by the host** (`init_*` sidecar keys,
      `append_initial_state` in `cosim_host_main.cpp`), a stand-in until
      step 11's alignment; heading never comes from GNSS course.
      `scripts/run_integration_case.py --nav` runs it and the comparison.
      Case 11, seed 11, 20 s, Windows (host could not hold `--rtf 1`, 9.9 s
      behind at the end): position 0.64 m rms, velocity 0.11 m/s rms, attitude
      0.62 deg rms; z rms 1.07 for both, every sample inside 3 sigma; NIS
      2.70 / 2.86 / 0.12 (GNSS position, velocity, baro), the baro's matching
      the replay's 0.13 on the same logs. 26 fixes arrived more than 2.55 s
      late and were refused: a Windows pacing artifact, to be rechecked on
      Linux. With `--gps-latency 0.3` every fix was applied by rewind, z rms
      0.98 / 0.88.
- [x] Log the estimate and covariance beside the sensor logs:
      `nav_estimate.csv` (state and physical-coordinate sigmas after each IMU
      sample, as they stood then) and `nav_updates.csv` (validity time,
      application time, NIS, intervals replayed); headers in
      `examples/common/log_contract.hpp`.
      `examples/f16_trim_ecos/compare_navigation.py` maps the truth into LCI
      (checked against Aetherion's `truthToState` to 1e-15) and reports errors
      in metres and in sigmas.
- [x] `gnc.fmu` through `generateFMU()`, wired into the Ecos examples
      (2026-12-07, `modules/gnc/fmu`, `f16_trim_cosim --gnc`; the other
      examples still use their flight-computer processes). The FMU is the bus
      master of the IMU and BMP390 FMUs and the GPS FMU's UDP sink, steps
      last in a sequential Ecos step, takes the initial state from the plant
      through `init_*` inputs (latched at the first step) and publishes the
      estimate as FMI outputs the host logs as `nav_estimate.csv`. No
      magnetometer. Case 11, seed 11, 20 s, unpaced, Windows: position 0.52 m
      rms, velocity 0.035 m/s, attitude 0.61 deg; z rms 0.99 / 0.85, every
      sample inside 3 sigma; NIS 2.65 / 2.83 / 0.12; one fix too old (t = 0).
      With `--gps-latency 0.3`: 392 updates applied by rewind, z rms
      0.98 / 0.84. Two runs give byte-identical estimates; the integration
      workflow checks that. Diagrams: `doc/explanation/gnc_navigation.rst`.
- [x] Seeded Monte Carlo batch over the hosts (`--seed`) (2026-12-07):
      `scripts/run_navigation_batch.py` flies `f16_trim_cosim --gnc` per seed
      (cases 11 and 12; 13.x waits for `--gnc` in `f16_autopilot_cosim`),
      `scripts/aggregate_navigation_batch.py` reads the runs into the Monte
      Carlo ANEES against its chi-square band and the pooled NIS, and
      `.github/workflows/step10-monte-carlo.yml` runs it on Linux (10 seeds of
      200 s per job: 23 to 47 min). First batch, seeds 1-50, 200 s, W20 8 m/s,
      second half: case 11 velocity consistent (ANEES 3.01, 91 % in band), GNSS
      NIS 3.03 / 2.98; position (ANEES 14, mostly LCI y, 0.4-0.7 m slow wander
      under a 0.1 m sigma) and yaw (sigma collapses to ~1 deg while the error
      reaches 12-14 deg, in calm air too) overconfident; errors 0.39 m,
      0.023 m/s, 2.5 deg rms. Case 12 diverges in every seed (first blamed on the
      BMP390's rated floor; wrong, see 2026-12-25 below). Tables and reading: `doc/explanation/gnc_navigation.rst`, "Monte Carlo
      batch". `compare_navigation.py`'s rotation log is now finite near
      180 deg (it was dividing by sin of the angle).
- [ ] Judge on the cases already named in `TODO.md`: case 11 baseline, case 12
      degraded mode, 13.3 and 13.4 for heading. Turbulence on. Yaw covariance
      growing on case 11 without a magnetometer is expected.
      From the first batch: yaw false observability on case 11 (and the
      position overconfidence it plausibly drives through Earth rate) goes to
      Aetherion's step 7; case 12 fails, and gating will not change that
      (2026-12-25 below).

### Step 11 — Target timing and fault logic

- [ ] `apps/gnc_flight` with the estimator task; `renode-h743` for WCET and
      stack, and behaviour under scheduling jitter.
- [x] Time and stack of the filter by instruction count (2026-12-24,
      `apps/gnc_timing`, `scripts/run_gnc_timing.py`, Renode 1.16.1). An IMU
      step is 0.13 million instructions, an on-time fix 0.33 million, a fix
      100 ms late 3.6 million, against 1.92 million cycles per step. Stack
      21 KB. A fix now costs one rewind, not two.
- [ ] The same on a NUCLEO-H743ZI2, in cycles.
- [x] Replay of a late fix spread over steps, decided by Onur (2026-12-24):
      `NavigationFilter::setReplayBudget`, 4 intervals per step on the target,
      off by default. Peak 0.72 million instructions for any latency, was 3.6
      million at 100 ms. Bit-identical once caught up.
- [x] The spread replay in manoeuvres (2026-12-24): cases 13.1 to 13.4 and
      reversing 4 g turns (`scripts/fly_hard_turns.py`), 100 ms latency. At most
      2 mm rms in position and 0.003 m/s rms in velocity against replay at once.
- [x] The autopilot on the estimate, with latency (2026-12-24): `--feedback nav`
      in `f16_autopilot_cosim`. A fix 100 ms late does not disturb the loop. The
      estimate has to be blended in, or its steps saturate the ailerons.
      `doc/explanation/gnc_navigation.rst`, "Flying on the estimate".
- [x] `GncControlTask` runs at 250 Hz, decided by Onur (2026-12-24), before that
      100 Hz. The F-16 autopilot tolerates 11 ms from state to surface; a 100 Hz
      loop takes 15 ms or more, a 250 Hz one through sensors and filter 10 ms.
- [ ] **Check-cases 13.x flown at the old 0.01 s step** had the ailerons at their
      stops for about 70 % of the run and still passed. Their logs excite the
      filter differently from a clean flight. Fly again what is kept from them.
- [x] Magnetometer in the filter: configuration `nav-baro-gnss-mag19` (19 error
      states, hash `0x2a3fc7a1274420d5`, Aetherion PR #183), `addMagnetometer()`,
      and the MMC5983MA in `gnc.fmu` with `--gnc-mag`. Off by default.
      `doc/explanation/gnc_navigation.rst`, "The magnetometer".
- [ ] The 19-state filter needs a third more instructions at its peak (0.97
      million, budget 4) than the 16-state one. Decide the replay budget on a
      board; 3 lowers the peak by about a fifth.
- [x] Soft iron: `--mag-calibrate <tilt>` fits it before the flight and the GNC FMU
      corrects each reading before the filter. With 2 % soft iron case 13.3 goes
      from 1.20 deg of heading error to 0.04 deg. Needs 30 deg of tilt or more.
- [ ] **Magnetometer misalignment.** The fit cannot see a constant rotation against
      the airframe, and the filter is overconfident about it. Measure it on the
      installation, or estimate it.
- [x] `MagneticCalibration::solve()` estimates its own error and refuses a
      correction above 0.2 uT (`kUncertain`). It used to report success at 10 deg
      of tilt with an error of 12 uT.
- [ ] Calibration on the target: manoeuvre, storage, and the correction in the
      magnetometer task.
- [ ] Magnetometer, still open: on by default or not; `f16_flight_computer
      --nav-config` does not fuse it; drawn hard iron as a truth
      column, for the bias ANEES.
- [x] Generated C re-delivered from `ea14856e`, the merge commit of Aetherion
      PR #183 (2026-12-25). Only the generator-commit line changed; the golden
      vectors are byte-identical.
- [ ] IMU scale and misalignment errors are not in the filter. In the 4 g turns
      0.2 % and 1 mrad raise the velocity error from 0.035 to 0.149 m/s rms.
- [ ] Innovation gating and sensor health, through `modules/fault`.
      **In progress (branch `gnc/step11-innovation-gating`).** Built: the gate
      in `SquareRootFilter::update` (a measurement whose whole-measurement NIS
      exceeds its kind's limit is not applied, and the state and factor are
      untouched; `kNoGate` is the default, so nothing changes unless a limit
      is set), per-sensor counters inside the filter so a rewind restores them,
      `GateConfig` / `sensorHealth()` on `NavigationFilter` (unhealthy after N
      gated in a row, recovered by the first that passes),
      `navigation_faults.h` (codes 0x0201..0x0203, warnings, in the
      `FaultRegistry`), and the `gnc.fmu` parameters `gate_nis_gnss`,
      `gate_nis_baro`, `gate_unhealthy_after` with `updates_gated` and
      `unhealthy_*` outputs. Not yet: the limits are *not chosen* (16.27 for 3
      dof and 10.83 for 1 dof, the 0.1 % points, are the textbook starting
      values, not tuned ones), nothing enables the gate in the Monte Carlo
      workflow, and case 12 has not been flown with it. Unit tests
      (`gnc.navigation_filter`, `testGate`) have not run anywhere yet.
      A NIS gate alone will not save case 12: 46 of 50 seeds have a mean
      barometer NIS of 0.43 to 1.1 and still diverge (2026-12-25).
- [ ] **Barometer without a GNSS fix from the start** (2026-12-25). The update
      gives false confidence in tilt while the gyro bias is unknown; case 11
      without GNSS does the same, so it is not the BMP390's rating. After 60 s
      of GNSS the filter survives a 140 s outage (11 seeds, ANEES tilt 0.9).
      `doc/explanation/gnc_navigation.rst`, "Without a fix from the start".
      Decided by Onur the same day: the estimate is not valid before GNSS has
      aligned it, and an outage flight takes over as the degraded mode.
      Changing the update (Aetherion) is left for later.
- [x] Validity of the estimate (2026-12-25): `NavigationFilter::validity()`,
      fault 0x0205, `nav_valid` of the GNC FMU, after 30 s of GNSS. Measured:
      ANEES tilt 21 after 10 s, 2.5 after 20 s, 1.8 after 30 s (9 seeds each).
      `--gps-outage` in both F-16 hosts, `11-outage` in the batch and the
      judge; case 12 passes when it is never called valid.
- [x] The autopilot acts on it (2026-12-25): `--feedback nav` flies on the truth
      until the estimate is valid, then changes over without a step.
      `--command-delay` flies the manoeuvres after that: 20 of 20 flights in
      tolerance with the magnetometer, 18 of 20 without.
      `doc/explanation/gnc_navigation.rst`, "Changing over to the estimate".
      `--feedback-from start` is the old behaviour.
- [x] The 50-seed `11-outage` batch (2026-12-25): PASS, 74.6 m and 0.27 deg of
      tilt rms from 10 s on. `results/sensor-fusion/step10/2026-12-25-outage/`.
- [ ] Alignment and in-air reinitialisation. Heading initialisation must not
      use GNSS course (2.28 degrees from yaw in a 10 m/s crosswind).
- [ ] Innovation telemetry to the ground station.
- [ ] Send the fault cases back to Aetherion as injected scenarios.

## Deferred

- Soft iron in the filter, as a state or by calibration on the ground.
- Second vehicle configuration (rocket): after step 9.
- FIR group delay: `hemerion-rtl` is not a submodule on `main` and no FIR is
  in the sensor chain. When one enters, its group delay must be declared to
  the filter.
- Sub-step emission cadence in the FMUs: still not needed.
- A Hemerion-owned FMI master in `sim/fmi`: Ecos is sufficient for this work.
