.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _how-to:

How-to guides
=============

How-to guides are recipes for a goal you already have. They assume you know the
project's vocabulary and give the steps, without teaching or justifying them.
If you are new, start with the :ref:`tutorials`; for why something is built the
way it is, see :ref:`explanation`.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Guide
     - Goal
   * - :doc:`swil_windows_setup`
     - Run the SWIL tests on a Windows machine, with Renode in WSL2.
   * - :doc:`run_rocket_gps_cosim`
     - Build and run the rocket co-simulation and check its plant against the
       published trajectory.
   * - :doc:`run_f16_trim_cosim`
     - Build and run the F-16 trim flyouts (check-cases 11 and 12).
   * - :doc:`run_f16_autopilot_cosim`
     - Build and run the closed-loop autopilot check-cases (13.1 to 13.4).
   * - :doc:`run_navigation_filter`
     - Run the navigation filter in the loop, singly or as a Monte Carlo batch.
   * - :doc:`fly_with_magnetometer`
     - Calibrate the magnetometer and give it to the navigation filter.
   * - :doc:`measure_filter_timing`
     - Measure the navigation filter's time and stack on the STM32H743.
   * - :doc:`fly_f16_with_px4`
     - Fly the F-16 with PX4 on Hemerion's sensors and compare the two
       navigation filters.
   * - :doc:`fly_f16_with_px4_bridge`
     - The same flight through Aetherion's PX4 bridge: faster, with scenarios,
       and several at once.

.. toctree::
   :hidden:
   :maxdepth: 1

   swil_windows_setup
   run_rocket_gps_cosim
   run_f16_trim_cosim
   run_f16_autopilot_cosim
   run_navigation_filter
   fly_with_magnetometer
   measure_filter_timing
   fly_f16_with_px4
   fly_f16_with_px4_bridge
