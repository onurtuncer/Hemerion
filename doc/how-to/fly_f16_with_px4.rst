.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_fly_f16_with_px4:

How to fly the F-16 with PX4 on Hemerion's sensors
==================================================

``examples/f16_px4/f16_px4.py`` flies Aetherion's F-16 with unmodified PX4
SITL. PX4 and Hemerion's ``NavigationFilter`` get the same decoded IMU,
barometer, GNSS and magnetometer samples, and the run ends with the errors of both filters
against the plant's truth.

Prepare
-------

On Linux or in WSL2:

#. Build PX4 v1.18.0 and Aetherion's ``F16Plant`` and ``F16Autopilot`` FMUs.
   Follow "How to fly the F-16 with PX4 using the probe" in Aetherion's
   documentation. Aetherion must be 0.22.0 or later.
#. Build Hemerion's FMUs and install the Python packages:

   .. code-block:: bash

      cmake --preset fmu-native && cmake --build --preset fmu-native
      pip install fmpy pymavlink numpy pyulog

Fly
---

.. code-block:: bash

   python3 examples/f16_px4/f16_px4.py --aetherion ../Aetherion \
       --fmus ../Aetherion/build/models/fmi2 \
       --hemerion-fmus build/fmu-native/fmus/fmi2 \
       --px4 ../PX4-Autopilot/build/px4_sitl_default \
       --turbulence 1.8 --seed 1 --out px4-run

A run takes about 200 s of wall time. PX4 arms at about 66 s of simulated time
and takes over from ``F16Autopilot``. ``PASS`` means that altitude, airspeed
and bank stayed within the limits.

To repeat the comparison without flying again:

.. code-block:: bash

   python3 examples/f16_px4/compare_filters.py px4-run

Results
-------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - File in ``--out``
     - Content
   * - ``truth.csv``
     - Plant state at every step, and whether PX4 was armed.
   * - ``measured.csv``
     - The samples that both filters received.
   * - ``hemerion.csv``
     - Estimate and diagnostics of ``NavigationFilter``.
   * - ``px4.ulg``
     - PX4's flight log.
   * - ``comparison.txt``
     - RMS and mean errors of both filters.

If it fails
-----------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Message
     - What to do
   * - A line that names ``px4_measurement_v1.json``
     - The Aetherion checkout has another measurement contract. Use the
       release named in ``cmake/aetherion_interfaces.cmake``.
   * - ``Address already in use``
     - Close other simulators, PX4 and QGroundControl (ports 4560 and 14550).
   * - ``IMU count went from … to …``
     - A sensor part and the bridge do not run at the same step. Rebuild the
       FMUs.
   * - ``no controls from PX4``
     - PX4 stopped. Look at the end of ``px4_probe.log``.

See also
--------

* :ref:`gnc_px4_comparison` for what the comparison shows
* :ref:`gnc_fmu_measurements` for the sample outputs
