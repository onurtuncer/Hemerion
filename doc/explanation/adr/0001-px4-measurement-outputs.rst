.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _adr_0001:

ADR-0001: Decoded sensor outputs for the PX4 bridge, at a single 250 Hz rate
============================================================================

:Status: Proposed
:Date: 2026-12-24
:Supersedes: The 100 Hz IMU rate decided on 2026-10-19 (``TODO-sensor-fusion.md``, step 4)
:Companion: Aetherion ADR-0008, "PX4 SITL bridge with Hemerion sensors"

Context
-------

Aetherion ADR-0008 adds ``aetherion_px4_bridge``, a co-simulation master that
flies an Aetherion plant with unmodified PX4. The primary configuration uses
Hemerion's sensors, so that PX4 and Hemerion's navigation filter work on the
same realistic measurements and can be scored against the same truth.

PX4 needs measurements in SI values. The sensor FMUs do not provide them:
they imitate the parts, and their data leaves as bytes on a shared-memory SPI
or I2C bus or as UBX over UDP. Only a controller that runs the drivers can
recover the values.

``hemerion_gnc_fmu`` already is that controller. It brings up the IMU and the
BMP390 with the on-target drivers, decodes the GPS stream and feeds
``NavigationFilter``, all inside the master's process and in lockstep. It
publishes the estimate, but not the samples it decoded.

Forces:

* Reading the IMU FIFO removes the samples, so a bus can have one reader only.
* PX4's simulator route expects IMU data at 250 Hz, so the bridge steps at
  4 ms with one IMU sample per step. The rate decided here on 2026-10-19 is
  100 Hz. Its reason was that the co-simulation can verify only one sample
  per step, and the step was 0.01 s. The same reason supports 250 Hz once the
  step is 4 ms.
* The maintainer does not want one rate for PX4 and another for flight.
* The filter keeps one snapshot of the whole filter per IMU sample for late
  fixes. The host's 256 snapshots cover 2.55 s at 100 Hz, but only 1.02 s at
  250 Hz.
* The magnetometer is not decoded by the GNC FMU. Its driver's blocking calls
  trigger a measurement and poll for it, but the part advances only when the
  master steps it, so those calls cannot complete inside one step.
* There is no airspeed sensor. At the F-16 trim point the dynamic pressure is
  about 13.4 kPa and the impact pressure about 14.4 kPa, beyond a 1 psi
  (6.9 kPa) transducer.
* Aetherion is MIT and must not depend on Hemerion. Sensor and driver code
  must not flow there.

Decision
--------

**Publish the decoded samples from** ``hemerion_gnc_fmu``. It implements the
measurement port contract, version 1, defined by Aetherion ADR-0008 and its
reference page ``px4_measurement_contract``. Hemerion follows that definition and does not keep a
second one.

.. graphviz::

   digraph px4_tie {
       rankdir=LR;
       node [shape=box];
       bridge [label="aetherion_px4_bridge\n(FMI master, Aetherion)"];
       plant [label="Plant FMU\n(Aetherion)"];
       px4 [label="PX4 SITL\n(unmodified)"];
       subgraph cluster_h {
           label="Hemerion";
           sens [label="Sensor FMUs"];
           gnc [label="hemerion_gnc_fmu\ndrivers"];
           ekf [label="NavigationFilter"];
           gnc -> ekf;
       }
       plant -> bridge [label="truth"];
       bridge -> sens [label="truth"];
       sens -> gnc [label="SPI, I2C, UBX"];
       gnc -> bridge [label="decoded samples"];
       ekf -> bridge [label="estimate (logged)"];
       bridge -> px4 [label="HIL messages"];
       px4 -> bridge [label="controls"];
       bridge -> plant [label="controls"];
   }

Outputs
~~~~~~~

* The IMU, barometer and GNSS channels come first. Each has a count that
  increases by one per decoded sample and a validity time in simulation time.
* The published value is exactly what the driver decoded, before gating,
  rewind or any filter correction. A sample the filter rejects is still
  published.
* The new outputs are registered after all existing ones, so existing value
  references do not change. Hosts that ignore them see no difference.
* The filter estimate is never sent to PX4. It is logged for comparison.

One rate: 250 Hz
~~~~~~~~~~~~~~~~

The IMU and the filter's propagation run at 250 Hz everywhere: the
target firmware, the GNC FMU, the example hosts, the baseline, the
integration gate and the PX4 configuration. This replaces the 100 Hz
decision. GNSS stays at 10 Hz, which is one fix every 25 steps, and the
barometer stays at its programmed rate.

* **Co-simulation step.** It becomes 4 ms wherever the filter runs, so there
  is still exactly one IMU sample per step from that step's plant state.
* **Noise.** The IMU's per-sample noise parameters are replaced by the
  noise densities already agreed: 5e-3 m/s²/√Hz and 2e-4 rad/s/√Hz. Keeping
  the per-sample defaults would lower the noise density by 37 % at 250 Hz.
* **History on the host.** 640 snapshots, which keeps the 2.55 s window.
* **History on the target.** The same window would need about 2.2 MB, too
  much for the STM32H743. The target build chooses a shorter history that
  covers its worst GNSS latency with margin; 128 snapshots give 0.5 s in
  about 430 KB, 64 give 0.25 s in about 215 KB (3.3 KB each, 19 error states).
* **Precision.** The filter keeps its state and its covariance factor in double.
  In float32 it is overconfident, and the higher rate makes that worse
  (:ref:`gnc_rate_250`). The STM32H743 computes double in hardware.
* **Firmware.** ``ImuDrvTask`` and ``EkfTask`` move from 10 ms to 4 ms, a
  whole number of 1 ms ticks. Covariance prediction may still run less often
  than propagation if the timing budget needs it.
* **Aetherion.** The filter mathematics is tuned in continuous time and does
  not change. Replay baselines and golden vectors are recorded again at
  250 Hz and delivered with their provenance.

The change is made in one switch per repository, not gradually, so results
at the two rates are never mixed. Logs and figures recorded at 100 Hz keep
their label as history and are not compared with new ones.

Version lock
~~~~~~~~~~~~

A Hemerion build and an Aetherion build work together only if they mean the
same thing by the same port. Three layers make sure of that:

* **Source.** ``cmake/aetherion_interfaces.cmake`` pins the contract version,
  the SHA-256 of its definition and the first Aetherion release that ships it.
  ``interfaces/`` holds a verbatim copy. A unit test and CI check them.
* **Build.** A target that uses the bridge calls
  ``hemerion_require_px4_measurement_contract()``, which refuses an Aetherion
  installation whose contract is missing or differs by one byte.
* **Run.** The GNC FMU publishes ``meas_contract_version``, and the bridge
  refuses a version it does not implement.

The plant pin in ``cmake/aetherion_plant_version.cmake`` stays separate. It
says which Aetherion build the baseline figures come from; the contract pin
says what the ports mean. A compatible fix in Aetherion moves neither.

Combinations tested together:

.. list-table::
   :header-rows: 1
   :widths: 20 20 20 20 20

   * - Hemerion
     - Contract
     - Aetherion
     - PX4
     - Status
   * - 0.11.0
     - 1
     - 0.22.0 or later
     - v1.18.0
     - Planned, not tested

A row is marked tested only by the scheduled three-way run, which names both
commits.

Magnetometer
~~~~~~~~~~~~

The GNC FMU drives the MMC5983MA when ``use_magnetometer`` is 1. The part's
bring-up, whose calls block, runs on a thread between initialisation and the
FMU's first step. The magnetometer FMU holds its own first step for it, so the
bring-up takes effect at the start time and the driver needs no change. The
first plan was a bring-up that advances one state per step.

The channel is published for PX4 and also enters Hemerion's filter. The decision
of 2026-10-08 kept it out until replay equivalence had passed. That is done, and
the maintainer asked for the magnetometer on 2026-12-24.

The bridge supplies the magnetic field as truth. It takes it from the World
Magnetic Model in Aetherion, which was ported from Hemerion's
``WorldMagneticModel``. The copyright holder agreed on 2026-12-24 to release
that code under MIT for Aetherion. Hemerion's own copy keeps its license,
because the firmware needs the model on the target.

Airspeed sensor
~~~~~~~~~~~~~~~

A differential-pressure part is added in the style of the others: device
model, on-target driver, protocol-accurate FMU. It senses impact pressure,
with noise, bias, temperature drift and tubing lag. The part must cover at
least 15 kPa for the F-16. The part number is chosen in that change, from a
datasheet.

Boundaries
~~~~~~~~~~

* No PX4 or MAVLink code enters Hemerion. PX4 is a test peer. The decision
  to use Hemerion's own ground-station protocol is unchanged.
* The bridge is not a replacement for the existing example hosts.
* Hemerion hosts the three-way test, because it may depend on Aetherion and
  the reverse is not allowed. It pins the Aetherion commit and PX4 version.
* No package combines Hemerion's FMUs with the bridge.

Alternatives and consequences
-----------------------------

*A separate decoder FMU.* Cleaner by name, but it would have to replace the
GNC FMU as bus reader and pass samples on to it, or PX4 and the filter could
not share them. That adds a step of delay or a second transport.

*Decoded outputs on each sensor FMU.* Simple, but it bypasses the wire
format, scaling and drivers, which are what these FMUs exist to exercise. It
would also give two values for one measurement.

*Decode the buses in the bridge.* Would move GPL driver code into an MIT
repository, or duplicate it. Rejected.

*100 Hz for flight and 250 Hz for PX4.* No baseline would have to be
recorded again, but results from PX4 runs would not describe the filter that
flies. Rejected by the maintainer.

*Keep 100 Hz and repeat samples to PX4.* PX4 would integrate a staircase and
may flag repeated values as stale. Rejected.

*Put the bridge here.* Discussed and rejected in Aetherion ADR-0008.

Consequences:

* Easier: one sample stream feeds two independent estimators; driver faults
  become visible in closed loop; the decoded stream can be logged and
  checked directly.
* Easier: one rate means that the baseline, the PX4 comparison and the
  firmware all describe the same filter.
* Harder: the GNC FMU carries an interface owned by another repository. A
  contract change needs a pull request in both repositories.
* Harder: every baseline is recorded again. Runs have 2.5 times as many
  steps, so Monte Carlo campaigns take longer. The filter's CPU load on the
  target rises by up to the same factor and has not been measured.
* The filter still starts from the true initial state, so a comparison with
  PX4 says nothing about alignment.
* The consistency defect of case 11 (position and yaw) was float32 rounding and
  is fixed with the change to double (:ref:`gnc_rate_250`).

Implementation sequence
-----------------------

1. The contract pin and its checks. Done with this record.
2. The switch to 250 Hz: step, noise densities, history, READMEs and
   integration gate, and the filter in double. Done. Still to record at
   250 Hz: the 50-seed campaign and Aetherion's golden vectors.
3. IMU, barometer and GNSS outputs. Done.
4. Three-way run with the F-16 in trim: feasibility step of Aetherion
   ADR-0008. Done for three seeds with a script
   (:ref:`howto_fly_f16_with_px4`). The field is constant, the World Magnetic
   Model's at the start position. Since 2026-12-30 also through Aetherion's
   bridge, with the field at the vehicle's position
   (:ref:`howto_fly_f16_with_px4_bridge`).
5. Magnetometer bring-up and channel. Done.
6. Airspeed part, driver, FMU and channel.
7. Scheduled three-way campaign with seeds.

Acceptance and enforcement
--------------------------

* With all noise, bias and scale errors set to zero, each published sample
  equals the truth input within the part's quantisation, and is stamped with
  the time of that truth.
* Over 200 s at a 4 ms step the IMU count rises by exactly one per step and
  no GNSS epoch or barometer conversion is lost.
* The Allan deviation of the published IMU stream matches the configured
  noise density and bias walk.
* After the switch, no build, script or document sets another IMU or
  propagation rate, except records marked as history.
* The seeded case 11 campaign is repeated at 250 Hz. NEES and NIS are
  reported beside the 100 Hz results, and any difference is explained before
  the new baseline is accepted.
* On the target, one propagation and one update fit in the 4 ms period with
  recorded margin. If they do not, this ADR is revisited.
* At the same rate, seeded runs give a bit-identical estimate with the new outputs
  present, and existing value references are unchanged. A test pins both.
* The model description passes the contract check of the Aetherion version
  pinned here.
* The scheduled three-way job stores the logs, both commits and the PX4
  version, and reports PX4 and Hemerion errors against truth for every seed.

Evidence
--------

Checked on 2026-12-24, on Linux with GCC 14:

* With every error term at zero, each of 50 000 consecutive IMU samples (200 s
  at 250 Hz) equals the truth of its step within half a register count. The
  count rises by one per step, and no GNSS epoch or barometer conversion is
  lost.
* One 60 s run at 100 Hz gives the same estimate, bit for bit, with and
  without the new outputs.
* Two runs with one seed give identical samples.
* PX4 v1.18.0 flew the F-16 on these samples for three seeds. See
  :ref:`gnc_px4_comparison`.
* On 2026-12-30 PX4 v1.18.0 flew it through Aetherion's bridge in turbulence of
  2.9 m/s RMS for five seeds, all within the limits. The largest deviations were
  11.0 m, 8.6 m/s and 4.7°.
* At an explicit 100 Hz, the build with the longer history and the density
  defaults gives the same estimate, bit for bit, as the one before.
* The integration gate passes at 250 Hz against the pinned Aetherion.
* The four autopilot check-cases pass their reference checks at the 4 ms step.
* Case 11 over 20 seeds at both rates. In float32 the filter was overconfident,
  far more so at 250 Hz. In double, position, velocity and yaw are consistent
  at both rates. See :ref:`gnc_rate_250`.

* On the target, by instruction count: prediction and an on-time fix fit in the
  4 ms period. A late fix replayed at once does not. Spread over steps, its
  peak is 0.72 million instructions whatever the latency
  (:ref:`gnc_target_timing`). A board has to confirm this in cycles.

Not checked: the Allan deviation of the published stream, cycles on a real
board, and Windows.

Related documents
-----------------

* :ref:`gnc_navigation`
* :doc:`../sensor_models`
* `Aetherion ADR series <https://github.com/onurtuncer/Aetherion/tree/main/doc/adr>`_
