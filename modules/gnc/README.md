# modules/gnc/

> **Status: skeleton and replay equivalence (step 9, first pass).** `hemerion_gnc` builds natively: generated C
> (`src/hemerion_ekf.{c,h}`, left-invariant `nav-baro-gnss-mag19` with covariance reset and relinearised GNSS updates, hash
> `0x1e66518a95f456f1`, delivered 2026-12-28 from Aetherion `16e4339`, PR #199, with CppADCodeGen 2.5.0) plus the hand-written square-root skeleton (`src/sqrt_filter.cpp`). The native
> test `gnc.replay_equivalence` replays Aetherion's golden vectors and `gnc.replay_refuses_wrong_hash` checks the hash
> gate. **Step 10, first part:** the measurement preprocessing (`geodesy.h`, `lci_frame.h`, checked against Aetherion's
> values by `gnc.conversions`) and `NavigationFilter` (`navigation_filter.h`), which feeds the filter in real time and
> applies late measurements by rewind and replay (`gnc.navigation_filter`); `f16_flight_computer --nav-config` runs it in
> the co-simulation loop, and `hemerion_gnc_fmu.fmu` (`fmu/`) runs the same drivers and filter inside the Ecos master
> (`f16_trim_cosim --gnc`). Not done: the target build (arm-none-eabi, Renode), alignment (the initial state is handed
> over by the host), fault logic, `apps/gnc_flight`; see [`TODO-sensor-fusion.md`](../../TODO-sensor-fusion.md) steps 9
> to 11. Block diagrams: `doc/explanation/gnc_navigation.rst`.

## Planned scope

The fixed-size, double-precision flight filter that runs on the STM32H743: an invariant (Lie group) EKF whose mathematics is
**not written here**. Aetherion owns the estimator — state blocks, process and measurement models, the double-precision
reference filter, its tuning and the code generator — and this module receives, per vehicle configuration, generated
plain C plus a configuration hash. Hemerion owns everything a sensor or a target touches: the hand-written skeleton
around the generated code, timing, delayed-measurement handling from the drivers' arrival stamps, fault logic, and the
closed-loop runs. Generated code may flow from Aetherion (MIT) into Hemerion (GPL-3.0); nothing flows back.

The 15-state quaternion EKF this README used to describe is superseded.

## Configuration: 19 error states

The state is composed from named blocks at build time, never resized at run time; a measurement a configuration lacks
is skipped, not modelled as a zero. Aetherion's `kNavBaroGnssMag19`:

| Block | Offset | Dim | Units | Model |
|---|---|---|---|---|
| Navigation core | 0 | 9 | rad, m/s, m | one SE₂(3) element (R, v, p) in the launch-centred inertial frame |
| Gyro bias | 9 | 3 | rad/s | random walk |
| Accelerometer bias | 12 | 3 | m/s² | random walk |
| Barometer bias | 15 | 1 | m of pressure altitude | random walk (a temperature offset drifts in a climb) |
| Magnetometer bias | 16 | 3 | µT | random walk; what calibration leaves of the hard iron |

* **Group** SE₂(3) × ℝ¹⁰. The strapdown kinematics are group-affine on the navigation core up to the gravity gradient;
  the biases stay Euclidean.
* **Frame** launch-centred inertial (LCI): origin at the launch point, axes local NED at t₀, then frozen in inertial
  space. No Earth-rate or Coriolis terms in the propagation, float32-safe positions, and it carries the rocket
  unchanged. GNSS and barometer models handle the time-dependent ECEF↔LCI rotation.
* **Updates** GNSS position, GNSS velocity, barometer, magnetometer. A build without a magnetometer skips
  that update; the first 16 states then behave as in `nav-baro-gnss16`, the configuration until 2026-12-24.
* **Error convention**: left-invariant with covariance reset since 2026-12-28 (Aetherion ADR-0009), right-invariant
  without reset before. Both are part of the configuration hash, so they cannot be mismatched silently. With the reset
  the two conventions are the same filter in exact arithmetic; the left-invariant one keeps its accuracy far from the
  origin and has the shorter transition code.
* **Covariance reset**: after every applied update the factor is multiplied by the group Jacobian of the correction,
  `S <- J(delta) S`, so that it describes the error about the corrected estimate.
* **Covariance form**: square root, `P = S S^T` (decided 2026-12-03; part of the hash as
  `covariance=square-root`). Time update by QR of `[Phi S, Lq]^T`, measurement update by Potter's square-root update on
  whitened scalar rows, chained in error-state space with one retraction at the end. A Joseph-form float32 covariance
  lost positive definiteness for the right-invariant error.
* **Precision**: state, factor and all products in double (decided 2026-12-24, before that float32). Float32 rounding
  made the filter overconfident in position and yaw, more so at 250 Hz: see `doc/explanation/gnc_navigation.rst`,
  "250 Hz and float32". The H743's FPU does double in hardware; an F4 build would do it in software.

  *Reference accuracy.* The golden vectors come from Aetherion's square-root filter. Until Aetherion v0.19.1 its
  factorisation of `Qd` dropped small variances (found with a quad-precision recursion, see Aetherion
  `doc/sensor_fusion.rst`, "Square-root covariance"), so long replays (60 s) showed the weakly observable
  accelerometer-bias-z variance about 0.5x the reference. That was the reference, not this skeleton. Against the
  corrected reference the float32 skeleton of that time deviated by 2 % in covariance over 60 s (limit 25 %). Goldens recorded
  before v0.19.1 are not a valid reference for runs longer than about 1 s.

Indices are never hard-coded: the skeleton is written against the generated block offsets.

## Rates (step 4)

| Stream | Rate | Why |
|---|---|---|
| IMU → state propagation | **250 Hz**, one strapdown step per sample | One rate for the firmware, the co-simulation and the PX4 bridge (ADR-0001), and what the co-simulation can verify: at `--step 0.004` the IMU FMU emits exactly one sample per step from the plant state of that step. A faster part rate inside a step only repeats the held input (the plant is zero-order-held between communication points), so 500 Hz would add samples, not information, until the FMUs emit at sub-step cadence. |
| Covariance prediction | ≤ 250 Hz, batched over IMU samples if the timing budget needs it (step 11) | |
| GNSS position + velocity | **10 Hz** | One NAV-PVT per 0.1 s, as every example emits it (`--gps-period`, independent of `--step`). The receiver's error is correlated over ~100 s, so 18 Hz would add little independent information for a higher interrupt load. Delayed fixes are applied at their validity time from the arrival stamps (step 10). |
| Barometer | the ODR the flight computer programs the BMP390 to | |

Aetherion tunes in continuous time from the IMU noise densities (`accel_noise_density_mps2_sqrt_hz`,
`gyro_noise_density_rad_s_sqrt_hz`), so a later change of rate changes the discretisation, not the tuning. A faster
target rate — 400–500 Hz with coning/sculling pre-integration from a faster driver ISR — is a later, separate step that
needs sub-step emission cadence in the FMUs first (deferred in `TODO-sensor-fusion.md`).

## Generated code and the contract test (step 9)

Aetherion's generator (CppADCodeGen, host-side only) emits plain C for the process and measurement functions and their
Jacobians for one configuration, plus a header with the dimension, the block offsets and the configuration hash, and
golden vectors recorded from the reference filter carrying the same hash. They are checked in under `src/` and never
edited by hand. The target has **no CppAD dependency**, and the `tools/gen_ekf_jacobians.cpp` once planned here will
not be written.

The contract between the two repositories is one test, under `test-native`: run the golden vectors through this
module and require agreement within the stated tolerance, refusing to run at all if the hash in the vectors differs from
the hash compiled in.

The filter skeleton is hand-written: double, fixed-size, no heap, ETL only, JSF++ rules; state propagation per IMU
sample, covariance prediction possibly batched, sequential scalar updates. It will be the first consumer of
`HEMERION_FLIGHT_SAFE_BEGIN/END`.

## In the loop (step 10)

`NavigationFilter<kHistory, kMeasurements, kApplied>` wraps the skeleton for real-time feeding:

* **IMU** samples go in as they arrive, on the IMU's own time base. Each interval is propagated with the average of its
  two bounding readings, as in Aetherion's replay harness.
* **Measurements** go in by validity time: GNSS at its epoch time, the barometer at SENSORTIME. One that falls inside an
  interval splits it (predict to it, apply, predict the rest); a GNSS fix applies position before velocity.
* **Late measurements** -- a GNSS fix arrives after the receiver's latency and the transport -- restore the snapshot
  kept before their validity time and re-run the intervals since. The result does not depend on arrival order; the test
  checks it is bit-identical to on-time delivery. The window is `kHistory - 1` IMU intervals; anything older is refused
  and counted, never applied out of order.
  `setReplayBudget(n)` spreads the re-run over IMU samples, n intervals each, so that a late fix fits in the target's 4 ms
  step; the estimate is the same once it has caught up.
* **Preprocessing** into the launch-centred inertial frame is double precision and heap-free: geodetic to ECEF, the
  Earth rotation since t0, `w_e x r` for velocity, the NED covariance rotated into LCI, US1976 pressure altitude.
  `initialCovarianceUpper` and `physicalVariance` map between physical sigmas and the left-invariant (body-axis) error coordinates.

One snapshot is a whole `SquareRootFilter` (about 2.4 KB); the host flight computer keeps 640 (2.55 s at 250 Hz). The
target's window and its cost are step 11's to measure.

`geodeticFromState` reads an estimate back out as geodetic position, NED velocity and ZYX Euler angles, the exact
inverse of `stateFromGeodetic` (`gnc.conversions` round-trips both).

## The flight computer as an FMU (`fmu/`)

`hemerion_gnc_fmu.fmu` (FMI 2 and 3, `generateFMU()`) is the navigation side of the flight computer, run by the Ecos
master in lockstep instead of as a separate process:

* **Bus master.** In `exit_initialisation_mode` it attaches to the IMU FMU's shared-memory SPI bus and the BMP390 FMU's
  shared-memory I2C bus (same default names and environment variables as those FMUs), binds the GPS FMU's UDP port, and
  brings both parts up with the on-target `ImuSpiDriver` and `Bmp390Driver`.
* **Each step**, last in a sequential step: drain the GPS datagrams, poll the barometer, read the IMU FIFO, publish.
  GPS first, so a fix is queued before the IMU samples that pass its validity time.
* **Initial state** through the `init_*` inputs, connected from the plant. Ecos transfers connections only after
  every model has left initialisation, so they are latched, and the filter started, at the first `do_step`.
* **Variables:** all listed in `doc/reference/gnc_fmu.rst`; `scripts/check_gnc_fmu_reference.py` keeps that page and the
  FMU in step.
* **Magnetometer:** off by default. `use_magnetometer` = 1 (host option `--gnc-mag <uT>`) also drives the MMC5983MA
  and fuses it. `mag_cal_*` hold a hard- and soft-iron calibration, applied before the filter (`--mag-calibrate`).

Case 11, seed 11, 20 s, unpaced: position 0.52 m rms, velocity 0.035 m/s, attitude 0.61 deg, every sample inside
3 sigma, NIS 2.65 / 2.83 / 0.12; two runs give byte-identical estimates.

Over seeds: `scripts/run_navigation_batch.py` (one run per seed) and `scripts/aggregate_navigation_batch.py` (Monte
Carlo ANEES and pooled NIS), on Linux through `.github/workflows/step10-monte-carlo.yml`. The first 50-seed batch and
what it says about yaw and case 12: `doc/explanation/gnc_navigation.rst`, "Monte Carlo batch".

## Dependencies once implemented

Per `modules/README.md`'s rules: `FreeRTOS::Kernel`, `ETL::etl`, and the BSP HAL headers only.

## Downstream: the `ekf_predict` FPGA IP

The `ekf_predict` IP block (maintained in the separate RTL repository) was sized for the superseded 15-state quaternion
design. It has to follow the configuration above — 16 states, block offsets from the generated header, the covariance
form step 7b chooses — before it can accelerate this filter.

## Open question

Whether `gnc::EkfCore` and `gnc::Se3Controller` (named in earlier design notes) survive as the actual class names. The
controller side is not designed yet: as wired today the F-16 autopilot reads plant truth, including air data
(airspeed, α, β, density) that a navigation filter does not estimate, so closing the loop on estimates (step 10) needs
a decision on where those come from.
