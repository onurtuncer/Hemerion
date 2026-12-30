.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_fly_f16_with_px4_bridge:

How to fly the F-16 with PX4 through Aetherion's bridge
=======================================================

``examples/f16_px4/fly_bridge.py`` puts Hemerion's sensors into Aetherion's F-16
profile and starts ``aetherion_px4_bridge`` and PX4. PX4 gets the IMU,
barometer, GNSS and magnetometer samples that Hemerion's drivers decode. The
airspeed sensor is the bridge's ideal one, because Hemerion has none yet.

Use this for flights. To compare Hemerion's ``NavigationFilter`` with PX4's
filter, use :doc:`fly_f16_with_px4`.

Prepare
-------

On Linux or in WSL2:

#. Build PX4 v1.18.0, Aetherion's bridge and its FMUs. Follow "How to fly the
   F-16 with PX4" in Aetherion's documentation. Aetherion must be newer than
   0.24.0: the bridge's profile needs ``every``, ``initial_inputs`` and the
   ``field`` source.
#. Build Hemerion's FMUs and install the Python packages:

   .. code-block:: bash

      cmake --preset fmu-native && cmake --build --preset fmu-native
      pip install fmpy pymavlink

Fly
---

.. code-block:: bash

   python3 examples/f16_px4/fly_bridge.py --aetherion ../Aetherion \
       --bridge ../Aetherion/build/tools/px4_bridge/aetherion_px4_bridge \
       --fmus ../Aetherion/build/models/fmi2 \
       --hemerion-fmus build/fmu-native/fmus/fmi2 \
       --px4 ../PX4-Autopilot/build/px4_sitl_default \
       --scenario 1e-3 --seed 1

``PASS`` means that altitude, airspeed and bank stayed within Aetherion's limits.

Useful options:

* ``--scenario``: ``calm``, ``1e-2``, ``1e-3`` or ``1e-5``, as in Aetherion's
  profile.
* ``--seed``: sets the turbulence and every sensor.
* ``--speed max``: as fast as the computer allows.
* ``--instance N``: for several flights at once. Give each its own ``--out``.

``--out`` (default ``px4-bridge-run``) receives the profile that was flown, the
bridge's log, PX4's console output and its flight log.

If it fails
-----------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Message
     - What to do
   * - ``unknown key 'sensors.fmus[…].every'``
     - The bridge is too old. Build a newer Aetherion.
   * - A line that names ``px4_measurement_v1.json``
     - The Aetherion checkout has another measurement contract. Use the release
       named in ``cmake/aetherion_interfaces.cmake``.
   * - ``FMU '…': no file '…'``
     - Build Hemerion's FMUs, or correct ``--hemerion-fmus``.

See also
--------

* :ref:`gnc_fmu_measurements` for the sample outputs
* "PX4 bridge" in Aetherion's documentation for the profile format
