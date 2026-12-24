.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_magnetometer:

How to fly with the magnetometer
================================

Give the navigation filter a calibrated magnetometer in the co-simulation. The
filter does not use the magnetometer unless you ask for it.

Fly
---

.. code-block:: bash

   ./f16_trim_cosim --gnc --seed 11 --stop 100 --step 0.004 --gps-period 0.1 \
       --imu-rate 250 --rtf 0 --gnc-mag 0.5 --mag-calibrate 45

``--gnc-mag`` is the noise per axis that the filter assumes, in µT.
``--mag-calibrate`` is the largest pitch and roll of the calibration manoeuvre,
in degrees. ``f16_autopilot_cosim`` takes the same options.

#. Check the calibration line. The field error after it should be well below
   1 µT:

   .. code-block:: text

      [cosim] magnetometer calibrated from 600 readings, tilt up to 45 deg: largest
      field error ... uT before, ... uT after; the fit's own uncertainty ... uT

#. Compare the estimate with the truth, as in :ref:`gnc_navigation_howto`.

.. warning::

   Do not leave out ``--mag-calibrate`` when there is soft iron. The filter then
   becomes sure of a wrong heading (:ref:`gnc_magnetometer`).

Change the installation
-----------------------

The simulated aircraft has 1 µT of hard iron per axis (1 sigma) and no soft iron.
To make it worse:

.. code-block:: bash

   ... --mag-hard-iron 3 --mag-soft-iron 0.02

Each seed draws its own installation.

Fly many seeds
--------------

.. code-block:: bash

   python scripts/run_navigation_batch.py --bin build/examples-native/examples/f16_trim_ecos \
       --case 11 --seeds 1-20 --gnc-mag 0.5 --mag-soft-iron 0.02 --mag-calibrate 45 \
       --out results/mc-mag

Calibrate from your own readings
--------------------------------

#. Turn the vehicle through all headings while it pitches and rolls by 45° or
   more. Closer to the magnetic poles, use more.
#. Give every reading to the fit, then solve with the local field strength:

   .. code-block:: cpp

      hemerion::sensors::mag::MagneticCalibration calibration;
      // for each reading:
      calibration.add_sample(sample.mag_x_ut, sample.mag_y_ut, sample.mag_z_ut);

      hemerion::sensors::mag::MagCorrection correction;
      if (calibration.solve(field.intensity_nt() * 1e-3, correction) !=
          hemerion::sensors::mag::MagCalibrationError::kNone)
      {
        // fly the manoeuvre again, with more tilt
      }

#. Set the GNC FMU's ``mag_cal_*`` parameters (:ref:`gnc_fmu`) from
   ``correction``, or call ``correction.apply()`` on each reading yourself.
#. Measure the rotation between the magnetometer and the airframe separately. The
   fit cannot see it.

If it fails
-----------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Message
     - What to do
   * - ``the magnetic calibration is refused``
     - Raise ``--mag-calibrate``. In your own code the reason is ``kUncertain``,
       ``kDegenerate`` or ``kNotEllipsoid``: more tilt cures all three, less noise
       also helps the first.
   * - ``--mag-calibrate needs --seed``
     - Add a seed. Without one the magnetometer in flight is not the calibrated one.
   * - ``MMC5983MA bring-up failed``
     - In your own master, step the magnetometer's FMU before the GNC FMU and set its
       ``bring_up_timeout_s`` above 0.
   * - ``--mag-date must lie in the field model's validity``, or from the FMU
       ``mag_date_year is outside the World Magnetic Model's validity``
     - Use a date the model covers, 2025 to 2030.

See also
--------

* :ref:`gnc_fmu` for every parameter
* :ref:`gnc_magnetometer` for what the magnetometer changes, and
  :ref:`sensor_magnetic_calibration` for how the calibration judges itself
