.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _gnc_navigation_howto:

How to run the navigation filter in the loop
============================================

Run the navigation filter in the co-simulation and compare its estimate with
the plant truth, singly or as a seeded Monte Carlo batch. For how the filter is
built, what it consumes and what the results mean, read :ref:`gnc_navigation`.

Run one flight
--------------

.. code-block:: bash

   ./f16_trim_cosim --gnc --seed 11 --stop 20 --step 0.004 --gps-period 0.1 \
       --imu-rate 250 --rtf 0
   python compare_navigation.py --truth results/f16_truth.csv \
       --estimate results/nav_estimate.csv

Do not start ``f16_flight_computer`` as well: both would master the same buses.
``--gnc-fmu`` points at another build of the FMU, and ``--nav-csv`` moves the
log.

To see the filter as the target runs it, with a real receiver's delay, add
``--gps-latency 0.1 --gnc-replay 4``. A late fix is then re-run over several
steps (:ref:`gnc_target_timing`).

To give the filter a magnetometer, see :ref:`howto_magnetometer`.

Lose GNSS in flight
-------------------

Take the fix away at a chosen time, here from 60 s to the end:

.. code-block:: bash

   ./f16_trim_cosim --gnc --seed 11 --stop 200 --step 0.004 --gps-period 0.1 \
       --imu-rate 250 --rtf 0 --gps-outage 60,201

The host prints since when the estimate was valid::

   [cosim] gnc: estimate valid from t = 30.104000 s

If it prints ``NEVER VALID``, the filter had less than 30 s of GNSS. Do not use
that estimate: its sigmas are wrong too (:ref:`gnc_validity`). For many seeds,
give the batch below ``--case 11-outage``.

Fly hard turns
--------------

The check-cases manoeuvre gently. For reversing 4 g turns, through the same
sensor FMUs but without a plant:

.. code-block:: bash

   python scripts/fly_hard_turns.py --fmus build/fmu-native/fmus/fmi2 --seeds 1-10

It compares no latency, a late fix replayed at once, and a spread replay.
``--scale-errors`` adds IMU scale and misalignment errors.

Fly the autopilot on the estimate
---------------------------------

.. code-block:: bash

   ./f16_autopilot_ecos/f16_autopilot_cosim --case 13.3 --rtf 0 --gnc --feedback nav \
       --gnc-mag 0.5 --command-delay 40 --stop 100 --gps-latency 0.1 --gnc-replay 4

The autopilot flies on the plant's true state until the estimate is valid, and
the host says when it changes over::

   [cosim] autopilot on the estimate from t = 30.204 s

``--command-delay`` moves the manoeuvre behind that. Without it the turn is over
before the estimate is used. To fly on the estimate from t = 0, as before
2026-12-25, use ``--feedback-from start`` instead.

Then check the flight, the ailerons included, with
``examples/f16_autopilot_ecos/verify_trajectory.py --case 13.3``. If the host
reports that no IMU sample reached the GNC FMU, a killed run has left its buses
behind: remove ``/dev/shm/hemerion_*``.

Run a Monte Carlo batch
-----------------------

Fly one case over many seeds and judge the ensemble. The seed convention and
the ANEES and NIS statistics are explained in :ref:`gnc_navigation`.

.. code-block:: bash

   python scripts/run_navigation_batch.py --bin build/examples-native/examples/f16_trim_ecos \
       --case 11 --seeds 1-20 --stop 200 --turbulence 8 --out results/mc-case11

On Linux, ``.github/workflows/step10-monte-carlo.yml`` (manual dispatch) splits
the seeds over jobs and writes the tables to the job summary.
