.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _gnc_fmu_measurements:

Decoded sample outputs of the GNC FMU
=====================================

``hemerion_gnc_fmu`` publishes the newest sample of each sensor it reads. The
port names, types and units are those of the PX4 measurement contract,
version 1, which Aetherion owns and ``interfaces/px4_measurement_v1.json``
copies. This page describes what Hemerion puts in them.

.. list-table::
   :header-rows: 1
   :widths: 14 30 56

   * - Channel
     - Source
     - Content
   * - IMU
     - ``ImuSpiDriver``, ``convert_raw_to_si``
     - One count per sample taken from the part's FIFO. ``imu_t_s`` is the
       sample's own stamp, truncated to 1 µs.
   * - Barometer
     - ``Bmp390Driver``
     - One count per conversion, 50 per second as programmed. ``baro_t_s`` is
       SENSORTIME, unwrapped to the wrap nearest the filter's time.
   * - GNSS
     - ``GpsDriver`` (UBX-NAV-PVT)
     - One count per epoch, with or without a fix. ``gnss_t_s`` is the start
       time plus (epoch − 1) × ``fix_period_s``.
   * - Magnetometer
     - ``Mmc5983maDriver``
     - One count per reading, 50 per second as programmed. The part has no clock:
       ``mag_t_s`` is the end of the step the reading was taken in, less
       ``mag_latency_s``. The bridge offset is removed, hard and soft iron are
       not, even when the filter gets corrected readings (``mag_cal_*``). With ``use_magnetometer`` = 0, the default, the count stays 0.
   * - Airspeed
     - –
     - Absent.

Values
------

* A value is what the driver decoded. Gating, rewind and refusal by the filter
  do not affect it.
* ``gnss_fix_type`` is 1 for no fix, 2 for a two-dimensional and 3 for a
  three-dimensional fix. Before the first epoch the count is 0.
* If a step delivers several samples of one sensor, the outputs hold the last
  one and the count rises by the number of samples.
* The outputs are registered after all others. The value references of the
  estimate and the diagnostics are the same as without them.
* ``reset`` sets counts and values back to zero.

Resolution with every error term at zero:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Output
     - Largest difference from truth
   * - Specific force
     - 0.0061 m/s² (half of 1/800 g)
   * - Body rate
     - 5.3e-4 rad/s (half of 1/16.4 °/s)
   * - Pressure, temperature
     - within 0.1 Pa, 0.01 °C
   * - Magnetic field
     - within 0.02 µT
   * - Latitude, longitude
     - 1e-7°
   * - Height, velocity
     - within 2 mm, 1 mm/s

Checks
------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Test (``fmu-native`` preset)
     - Checks
   * - ``fmu.hemerion_gnc_fmu.px4_ports``
     - The packaged model description against the contract.
   * - ``fmu.hemerion_gnc_fmu.decoded_samples``
     - Every sample against the truth of its step, counts, stamps, a lost fix,
       and repeatability for one seed. Needs FMPy.

See also
--------

* :ref:`adr_0001` for why the samples leave here
* :ref:`howto_fly_f16_with_px4` for a use of them
