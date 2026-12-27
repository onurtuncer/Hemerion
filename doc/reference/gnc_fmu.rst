.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _gnc_fmu:

GNC FMU
=======

``hemerion_gnc_fmu`` (FMI 2 and 3, co-simulation) runs the flight computer's
sensor drivers and navigation filter. This page lists its variables. The decoded
samples it publishes for PX4 have their own page, :ref:`gnc_fmu_measurements`.
``fmu.hemerion_gnc_fmu.reference`` compares this page with the packaged FMU.

Parameters are read once, when the FMU leaves initialisation or at its first step.

Frame and links
---------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``lat0_deg``, ``lon0_deg``
     - 0
     - Origin of the launch-centred inertial (LCI) frame, geodetic. Its axes are north, east, down at the start time.
   * - ``alt0_m``
     - 0
     - Origin, height above the WGS-84 ellipsoid.
   * - ``fix_period_s``
     - 0.1
     - GNSS epoch period. Epoch *k*, from 1, is valid at (*k* − 1) periods.
   * - ``gps_port``
     - 5762
     - UDP port of the UBX-NAV-PVT stream.
   * - ``imu_range_dps``
     - 2000
     - Gyro full scale: 250, 500 or 2000. Must equal the IMU FMU's.
   * - ``bus_wait_s``
     - 10
     - Wall-clock time to wait for each sensor bus, and for the magnetometer's bring-up.

The bus names come from the environment, as for the sensor FMUs:
``HEMERION_IMU_FMU_SPI_BUS``, ``HEMERION_BMP390_FMU_I2C_BUS`` and
``HEMERION_MMC5983MA_FMU_I2C_BUS``.

Process noise
-------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``gyro_noise_density``
     - 0.0002
     - rad/s/√Hz
   * - ``accel_noise_density``
     - 0.005
     - m/s²/√Hz
   * - ``gyro_bias_walk``
     - 2e-06
     - rad/s/√s
   * - ``accel_bias_walk``
     - 2e-05
     - m/s²/√s
   * - ``baro_bias_walk``
     - 0.05
     - m/√s
   * - ``mag_bias_walk``
     - 0.001
     - µT/√s

Measurement noise
-----------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``baro_sigma_m``
     - 1
     - Pressure altitude.
   * - ``gnss_horizontal_sigma_m``
     - 1.5
     - Used when a fix carries no horizontal accuracy.
   * - ``gnss_vertical_sigma_m``
     - 3
     - Used when a fix carries no vertical accuracy.
   * - ``gnss_speed_sigma_m_s``
     - 0.1
     - Used when a fix carries no speed accuracy.
   * - ``mag_sigma_ut``
     - 0.5
     - Magnetic field, per axis. 0 publishes the readings and does not fuse them.

Initial sigmas
--------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``init_sigma_attitude_rad``
     - 0.0174533
     - Attitude about each world axis (1°).
   * - ``init_sigma_velocity_m_s``
     - 1
     - Velocity.
   * - ``init_sigma_position_m``
     - 10
     - Position.
   * - ``init_sigma_gyro_bias_rad_s``
     - 0.002
     - Gyro bias.
   * - ``init_sigma_accel_bias_m_s2``
     - 0.05
     - Accelerometer bias.
   * - ``init_sigma_baro_bias_m``
     - 20
     - Barometer bias.
   * - ``init_sigma_mag_bias_ut``
     - 2
     - Magnetometer bias. The hosts set 0.3 after a calibration.

Alignment
---------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``alignment_time_s``
     - 30
     - GNSS-aided time after which ``nav_valid`` becomes 1. A gap between fixes counts as 1 s at most. 0: at the
       first fix.

Innovation gate
---------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``gate_nis_gnss``
     - 0
     - A GNSS position or velocity with a larger NIS is not applied. 0: no gate.
   * - ``gate_nis_baro``
     - 0
     - The same for the barometer.
   * - ``gate_nis_mag``
     - 0
     - The same for the magnetometer.
   * - ``gate_unhealthy_after``
     - 10
     - Measurements gated in a row that make a sensor unhealthy.

Late measurements
-----------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``replay_intervals_per_step``
     - 0
     - IMU intervals re-run per IMU sample for a late measurement. 0: all at once. 1 is refused.

Magnetometer
------------

.. list-table::
   :header-rows: 1
   :widths: 34 14 52

   * - Parameter
     - Default
     - Meaning
   * - ``use_magnetometer``
     - 0
     - 1 drives the MMC5983MA. Its FMU must be stepped before this one, with ``bring_up_timeout_s`` above 0. 0 leaves the part alone.
   * - ``mag_date_year``
     - 2025
     - Date the World Magnetic Model is evaluated at.
   * - ``mag_latency_s``
     - 0.004
     - Age of the field in a reading at the end of the step in which it is read.
   * - ``mag_cal_hard_iron_x_ut``,
       ``mag_cal_hard_iron_y_ut``,
       ``mag_cal_hard_iron_z_ut``
     - 0
     - Hard iron *h* of a calibration, body axes.
   * - ``mag_cal_matrix_xx``, ``mag_cal_matrix_xy``, ``mag_cal_matrix_xz``,
       ``mag_cal_matrix_yx``, ``mag_cal_matrix_yy``, ``mag_cal_matrix_yz``,
       ``mag_cal_matrix_zx``, ``mag_cal_matrix_zy``, ``mag_cal_matrix_zz``
     - identity
     - Soft-iron correction *W* of a calibration, row by row. The filter gets *W* (*m* − *h*) for a reading *m*.

Inputs
------

The initial state, latched at the first step: ``init_lat_deg``, ``init_lon_deg``,
``init_alt_m``, ``init_v_north_m_s``, ``init_v_east_m_s``, ``init_v_down_m_s``,
``init_yaw_rad``, ``init_pitch_rad`` and ``init_roll_rad``. Later values are ignored.

Estimate
--------

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Output
     - Meaning
   * - ``nav_time_s``
     - Time of the estimate: the newest IMU sample.
   * - ``lat_deg``, ``lon_deg``, ``alt_m``
     - Geodetic position, height above the ellipsoid.
   * - ``v_north_m_s``, ``v_east_m_s``, ``v_down_m_s``
     - Velocity relative to the Earth.
   * - ``yaw_rad``, ``pitch_rad``, ``roll_rad``
     - Euler angles, body to north-east-down, order yaw, pitch, roll.
   * - ``replaying``
     - 1 while a spread replay has not caught up, so the estimate lacks a late measurement.

Filter state and sigmas
-----------------------

The 25 state values and 19 sigmas have the names of the columns of
``nav_estimate.csv``.

.. list-table::
   :header-rows: 1
   :widths: 24 38 38

   * - Block
     - State
     - Sigma
   * - Attitude, body to LCI
     - ``r00``, ``r01``, ``r02``, ``r10``, ``r11``, ``r12``, ``r20``, ``r21``, ``r22``
     - ``sig_att_x_rad``, ``sig_att_y_rad``, ``sig_att_z_rad`` (about the LCI axes)
   * - Velocity in LCI, inertial
     - ``v_x_m_s``, ``v_y_m_s``, ``v_z_m_s``
     - ``sig_v_x_m_s``, ``sig_v_y_m_s``, ``sig_v_z_m_s``
   * - Position in LCI
     - ``p_x_m``, ``p_y_m``, ``p_z_m``
     - ``sig_p_x_m``, ``sig_p_y_m``, ``sig_p_z_m``
   * - Gyro bias
     - ``bg_x_rad_s``, ``bg_y_rad_s``, ``bg_z_rad_s``
     - ``sig_bg_x_rad_s``, ``sig_bg_y_rad_s``, ``sig_bg_z_rad_s``
   * - Accelerometer bias
     - ``ba_x_m_s2``, ``ba_y_m_s2``, ``ba_z_m_s2``
     - ``sig_ba_x_m_s2``, ``sig_ba_y_m_s2``, ``sig_ba_z_m_s2``
   * - Barometer bias
     - ``b_baro_m``
     - ``sig_b_baro_m``
   * - Magnetometer bias
     - ``b_mag_x_ut``, ``b_mag_y_ut``, ``b_mag_z_ut``
     - ``sig_b_mag_x_ut``, ``sig_b_mag_y_ut``, ``sig_b_mag_z_ut``

Counters and diagnostics
------------------------

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Output
     - Meaning
   * - ``imu_samples``
     - IMU samples propagated.
   * - ``gnss_fixes``, ``baro_samples``, ``mag_samples``
     - Measurements handed to the filter.
   * - ``updates_applied``
     - Updates applied. A GNSS fix counts as two: position and velocity.
   * - ``updates_rejected``
     - Updates refused because a value was not finite or the innovation covariance not positive.
   * - ``updates_gated``
     - Updates stopped by the innovation gate.
   * - ``updates_too_old``
     - Measurements older than the 2.55 s window.
   * - ``rewinds``
     - Late measurements applied by rewind and replay.
   * - ``nav_valid``
     - 1 once GNSS has aided the filter for ``alignment_time_s``; stays 1 when GNSS is lost later. While 0, do not
       use the estimate.
   * - ``nav_valid_since_s``
     - Simulation time at which ``nav_valid`` became 1; −1 before.
   * - ``unhealthy_gnss_position``, ``unhealthy_gnss_velocity``, ``unhealthy_baro``, ``unhealthy_mag``
     - 1 while the sensor is gated over and over.
   * - ``nis_mean_gnss_position``, ``nis_mean_gnss_velocity``, ``nis_mean_mag``
     - Mean NIS so far. A consistent filter gives 3.
   * - ``nis_mean_baro``
     - Mean NIS so far. A consistent filter gives 1.
   * - ``gnss_delay_max_s``
     - Largest time from validity to application of a GNSS update.

See also
--------

* :ref:`gnc_navigation_howto` and :ref:`howto_magnetometer` to use it
* :ref:`gnc_navigation` for how it is built and why
