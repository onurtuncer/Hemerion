.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _explanation:

Explanation
===========

Explanation is background and reasoning: why the design is the way it is, what
the models assume, and what the results show. Nothing here is a procedure. For
steps see the :ref:`how-to` guides, and for exact declarations see
:ref:`reference`.

**Sensors and co-simulation**

.. list-table::
   :widths: 35 65

   * - :doc:`sensor_models`
     - How the four sensor hardware-simulator FMUs are built, and what each
       error model does and does not capture.
   * - :doc:`rocket_gps_ecos_cosim`
     - A rocket flown through all four sensors into the flight software: wiring,
       design decisions and results.
   * - :doc:`f16_trim_ecos_cosim`
     - Two F-16 trim flyouts, one inside every sensor envelope and one outside.
   * - :doc:`f16_autopilot_ecos_cosim`
     - The closed autopilot loop, its unavoidable delay, and the measured
       responses.

**Navigation**

.. list-table::
   :widths: 35 65

   * - :doc:`gnc_navigation`
     - How the navigation filter is split between Aetherion and Hemerion, how
       delayed measurements are handled, and what the Monte Carlo batch shows.

**Firmware and test infrastructure**

.. list-table::
   :widths: 35 65

   * - :doc:`bsp_freertos_wiring`
     - Why FreeRTOS and the MPU are wired the way they are on the STM32H743.
   * - :doc:`swil_harness`
     - How the SWIL test boots firmware in Renode, and what the first run
       uncovered in the BSP.
   * - :doc:`swil_windows_vs_linux`
     - Why the Windows SWIL flow is split in two and the Linux one is not.

**Decisions**

.. list-table::
   :widths: 35 65

   * - :doc:`adr/index`
     - Architecture decision records: what was decided, why, and what evidence
       would show that it works.

.. toctree::
   :hidden:
   :maxdepth: 1

   sensor_models
   rocket_gps_ecos_cosim
   f16_trim_ecos_cosim
   f16_autopilot_ecos_cosim
   gnc_navigation
   bsp_freertos_wiring
   swil_harness
   swil_windows_vs_linux
   adr/index
