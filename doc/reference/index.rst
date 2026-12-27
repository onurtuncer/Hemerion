.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _reference:

Reference
=========

Reference is a description of the machinery, organised the way the code is. It
states what is there and gives no advice; for how to use it see the
:ref:`how-to` guides, and for the reasoning behind it see :ref:`explanation`.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Page
     - Describes
   * - :doc:`api/index`
     - Every public header, generated from the source's documentation comments:
       modules, BSP hardware abstraction layer and simulation transports.
   * - :doc:`sensor_interfaces`
     - The sensor wire protocol, and the API pages behind each sensor.
   * - :doc:`gnc_fmu`
     - Every parameter, input and output of the flight computer's navigation FMU.
   * - :doc:`gnc_fmu_measurements`
     - The decoded sensor samples that the GNC FMU publishes.
   * - :doc:`/generated/metrixpp_report`
     - Cyclomatic complexity of the sources, regenerated on every build.

.. toctree::
   :hidden:
   :maxdepth: 2

   api/index
   sensor_interfaces
   gnc_fmu
   gnc_fmu_measurements
   /generated/metrixpp_report
