.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _adr_0001:

ADR-0001: Decoded sensor outputs for the PX4 bridge
===================================================

:Status: Proposed
:Date: 2026-12-24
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
* The bridge steps at 4 ms and needs exactly one IMU sample per step, that is
  250 Hz. The rate decided for the flight filter is 100 Hz (2026-10-19), and
  250 Hz is not a multiple of it.
* The filter keeps 256 IMU snapshots for late fixes: 2.55 s at 100 Hz, but
  only 1.02 s at 250 Hz.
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
FMU reference page. Hemerion follows that definition and does not keep a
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

Rates
~~~~~

* In the PX4 configuration the IMU part runs at 250 Hz and the filter
  propagates at that rate. The flight rate stays 100 Hz, and so do the
  baseline and the integration gate.
* The snapshot history becomes large enough for 2.55 s at 250 Hz, which is
  640 snapshots, in the host FMU only. The target's memory budget is not
  affected.
* IMU noise is set through the noise-density parameters, which are defined
  independently of the sample rate. The per-sample parameters are not used.

Magnetometer
~~~~~~~~~~~~

The GNC FMU gains the MMC5983MA driver through a non-blocking bring-up that
advances one state per step. The channel is published for PX4. It does not
enter Hemerion's filter: the decision of 2026-10-08 stands.

The bridge must supply the magnetic field as truth. Hemerion's
``WorldMagneticModel`` has what is needed, but the bridge is MIT. Whether that
code is relicensed and moved to Aetherion is the copyright holder's decision
and is open in Aetherion ADR-0008.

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

*Keep 100 Hz and repeat samples to PX4.* PX4 would integrate a staircase and
may flag repeated values as stale. Rejected.

*Put the bridge here.* Discussed and rejected in Aetherion ADR-0008.

Consequences:

* Easier: one sample stream feeds two independent estimators; driver faults
  become visible in closed loop; the decoded stream can be logged and
  checked directly.
* Harder: the GNC FMU carries an interface owned by another repository, and
  there is a second IMU rate to test. A contract change needs a pull request
  in both repositories.
* The filter still starts from the true initial state, so a comparison with
  PX4 says nothing about alignment.
* The open consistency defect in case 11 (position and yaw) is not addressed
  here. Comparison results must mention it while it is open.

Implementation sequence
-----------------------

1. IMU, barometer and GNSS outputs, once the contract is merged in Aetherion.
2. 250 Hz configuration and the longer snapshot history.
3. Three-way run with the F-16 in trim: feasibility step of Aetherion
   ADR-0008.
4. Non-blocking magnetometer bring-up and channel.
5. Airspeed part, driver, FMU and channel.
6. Scheduled three-way campaign with seeds.

Acceptance and enforcement
--------------------------

* With all noise, bias and scale errors set to zero, each published sample
  equals the truth input within the part's quantisation, and is stamped with
  the time of that truth.
* Over 200 s at a 4 ms step the IMU count rises by exactly one per step and
  no GNSS epoch or barometer conversion is lost.
* The Allan deviation of the published IMU stream matches the configured
  noise density and bias walk at both 100 Hz and 250 Hz.
* Existing seeded runs give a bit-identical estimate with the new outputs
  present, and existing value references are unchanged. A test pins both.
* The model description passes the contract check of the Aetherion version
  pinned here.
* The scheduled three-way job stores the logs, both commits and the PX4
  version, and reports PX4 and Hemerion errors against truth for every seed.

Evidence: none yet; this ADR is proposed. The facts above come from reading
``modules/gnc/fmu/fmu_main.cpp``, the sensor FMUs and
``TODO-sensor-fusion.md``. Nothing has been run against PX4.

Related documents
-----------------

* :ref:`gnc_navigation`
* :doc:`../sensor_models`
* `Aetherion ADR series <https://github.com/onurtuncer/Aetherion/tree/main/doc/adr>`_
