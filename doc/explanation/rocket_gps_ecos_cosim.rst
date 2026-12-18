.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _rocket_gps_ecos_cosim:

Rocket → GPS + IMU + Baro + Mag → Flight Software Co-Simulation (``examples/rocket_gps_ecos``)
==============================================================================================

``examples/rocket_gps_ecos`` couples six independently developed pieces into
one sensor-in-the-loop scenario, orchestrated by the
`Ecos <https://github.com/Ecos-platform/ecos>`_ FMI co-simulation platform:

1. **Aetherion's two-stage rocket plant** (``TwoStageRocket.fmu``) supplies the
   *truth* trajectory — a 6-DoF rocket (NASA TM-2015-218675 Scenario 17:
   DAVE-ML aero/propulsion/inertia tables, J2 gravity, stage separation)
   integrated with a Radau IIA RKMK scheme on SE(3).
2. **Hemerion's GPS hardware-simulator FMU** (``hemerion_gps_fmu.fmu``, from
   ``modules/sensors``) turns that truth into what a real u-blox M9N would
   report: Gaussian position/velocity noise plus the receiver's self-reported
   accuracies, gated through the receiver's **dynamics envelope** — the COCOM
   export limits, which stop navigation output above 18 km *and* 515 m/s — and
   encoded as **wire-exact UBX-NAV-PVT frames** sent over UDP, one frame per
   co-simulation step whether or not that frame carries a solution.
3. **Hemerion's IMU hardware-simulator FMU** (``hemerion_imu_fmu.fmu``, also
   from ``modules/sensors``) turns true body-frame specific force and angular
   rate into what a tactical-grade MEMS part would latch: per-run turn-on bias
   plus white noise, quantized to **16-bit register counts** (±40 g /
   ±2000 °/s sensitivity) and framed as Hemerion IMU raw-sample packets into
   the part's **sample FIFO** at 100 Hz — ten per co-simulation step. It does
   not send them anywhere: it is an **SPI peripheral**, and answers
   chip-select-framed transfers on a bus carried in shared memory.
4. **Hemerion's BMP390 barometer-simulator FMU** (``hemerion_bmp390_fmu.fmu``,
   also from ``modules/sensors``) takes exactly one truth input — altitude —
   maps it through the ICAO Standard Atmosphere and the part's error model,
   then *numerically inverts the real Bosch compensation polynomial* to the
   raw 24-bit ADC words a physical part would have converted. It answers a
   shared-memory **I2C bus** as a register-accurate part: ``CHIP_ID``, the
   21-byte calibration NVM, ``OSR``/``ODR``/``PWR_CTRL``, shadowed data +
   ``SENSORTIME`` bursts. It has no rate parameter: it converts at whatever
   ODR the flight computer programs into its registers — none while
   ``PWR_CTRL`` still reads sleep.
5. **Hemerion's MMC5983MA magnetometer-simulator FMU**
   (``hemerion_mmc5983ma_fmu.fmu``, also from ``modules/sensors``) takes the
   body-frame magnetic field the vehicle is flying through and turns it into
   18-bit register counts on a second shared-memory **I2C bus**. It is the
   only part in this scenario whose bring-up the flight computer *blocks* on:
   the MMC5983MA carries a Wheatstone-bridge offset specified only to
   ±0.5 gauss — the size of Earth's whole field — and removing it takes a
   SET, a measurement, a RESET, a second measurement and a final SET before
   the first useful reading exists. See :ref:`rocket_gps_ecos_mag`.
6. **The flight software sensor stacks** (``gps_flight_computer``) drive all
   four buses with the *unmodified* ``GpsDriver``/``UbxParser``,
   ``ImuSpiDriver``/``ImuPacketParser``/``convert_raw_to_si()``,
   ``Bmp390Driver``/``Bmp390Compensator`` and ``Mmc5983maDriver`` from
   ``modules/sensors`` — the same code the STM32H743 firmware cross-compiles.
   Only the transport shims differ from the target: a UDP socket where the
   receiver's UART would be, and shared-memory SPI and I2C buses where
   ``HAL_SPI_TransmitReceive`` / ``HAL_I2C_Mem_Read`` plus the GPIOs would be
   (or Renode's emulated peripherals, see :ref:`swil_windows_setup`).

.. code-block:: text

   ┌──────────────────────┐  FMI 2.0 variables    ┌──────────────────────┐  UBX-NAV-PVT    ┌────────────────────────┐
   │  TwoStageRocket.fmu  │  (Ecos connections)   │ hemerion_gps_fmu.fmu │  over UDP       │  gps_flight_computer   │
   │  Aetherion 6-DoF     ├──────────────────────>│ u-blox M9N simulator │────────────────>│  GpsDriver + UbxParser │
   │  rocket plant        │  lat, lon, alt,       │ noise + COCOM        │ 127.0.0.1:5762  │                        │
   │  (truth)             │  NED velocity         │ envelope + UBX enc.  │ 1 frame / step  │  ImuSpiDriver +        │
   │                      │                       └──────────────────────┘                 │  ImuPacketParser +     │
   │                      │  p/q/r (connections), ┌──────────────────────┐   SPI transfers │  convert_raw_to_si     │
   │                      │  specific force       │ hemerion_imu_fmu.fmu │<────────────────┤                        │
   │                      ├──────────────────────>│ MEMS IMU simulator:  │  over shared    │  Bmp390Driver +        │
   │                      │  (all connections)    │ bias + noise + regs  │──────  memory ─>│  Bmp390Compensator     │
   │                      │                       │ + 16 KiB sample FIFO │  bursts of      │                        │
   │                      │  altitude             └──────────────────────┘  raw counts     │  Mmc5983maDriver +     │
   │                      ├──────────────────────>┌──────────────────────┐ I2C transactions│  convert_raw_to_si     │
   │                      │                       │ hemerion_bmp390_fmu  │<────────────────┤                        │
   │                      │                       │ register-accurate    │  over shared    │  (the code the STM32   │
   │                      │                       │ BMP390: ISA + regs   │──────  memory ─>│  H743 firmware runs)   │
   │                      │                       │ + calibration NVM    │  raw ADC words  │                        │
   │                      │  position + attitude  └──────────────────────┘                 │                        │
   │                      │  -> body-frame field  ┌──────────────────────┐ I2C transactions│                        │
   │                      ├──────────────────────>│ hemerion_mmc5983ma   │<────────────────┤                        │
   └──────────────────────┘  (host-computed)      │ _fmu: MMC5983MA with │  over shared    │                        │
            │                                     │ SET/RESET bridge     │──────  memory ─>│                        │
            │                                     │ offset + hard iron   │  18-bit counts  └────────────────────────┘
            │                                     └──────────────────────┘
            └─ rocket_gps_cosim: Ecos master, fixed step 0.1 s (10 Hz GPS, 100 Hz IMU, baro + mag at programmed rates) ─┘

The arrow directions are the point. The receiver *talks*; the IMU, the
barometer and the magnetometer are *polled*. Modelling all four as byte
streams pushed at the flight computer would have exercised the packet parsers
and nothing else — no register map, no FIFO, no chip select, no ODR register,
no SET/RESET handshake, none of the sequence firmware actually runs against an
inertial part, a barometer or a magnetometer.

.. seealso::

   To build and run this example, see :ref:`rocket_gps_ecos_howto`.

.. contents:: On this page
   :local:
   :depth: 2

.. _rocket_gps_ecos_wiring:

---

Signal wiring
-------------

``rocket_gps_cosim`` builds the coupling with Ecos' C++ API
(``simulation_structure``). Every connection is 1:1: the rocket reports
geodetic position in **degrees**, which is what the GPS FMU takes, and NED
velocity in m/s, from which the receiver derives speed-over-ground and course
itself. Body rates wire straight into the IMU FMU:

.. note::

   This requires **Aetherion >= 0.13.0**. Older releases published geodetic
   position as ``out.lat_rad``/``out.lon_rad``, forwarding the library's
   internal radians to the FMI boundary unconverted -- so those outputs
   disagreed with the ``lat0_deg``/``lon0_deg`` parameters that seed the same
   quantity on the way in, and this page's table carried two ``rad -> deg``
   connection modifiers to compensate. 0.13.0 renamed the ports and converts
   inside the FMU, which is where the conversion belongs. The example's
   ``CMakeLists.txt`` reads ``modelDescription.xml`` out of the located
   ``TwoStageRocket.fmu`` and fails at configure time if the degree-valued
   ports are absent, rather than letting Ecos report a missing variable
   minutes into a build.

.. list-table::
   :header-rows: 1
   :widths: 34 32 34

   * - ``TwoStageRocket`` output
     - Ecos connection modifier
     - Sensor FMU input
   * - ``out.lat_deg``
     - —
     - ``gps::latitude_deg``
   * - ``out.lon_deg``
     - —
     - ``gps::longitude_deg``
   * - ``out.alt_m``
     - —
     - ``gps::altitude_m``
   * - ``out.v_north_m_s``
     - —
     - ``gps::v_north_mps``
   * - ``out.v_east_m_s``
     - —
     - ``gps::v_east_mps``
   * - ``out.v_down_m_s``
     - —
     - ``gps::v_down_mps``
   * - ``out.p_rad_s``
     - —
     - ``imu::p_rad_s``
   * - ``out.q_rad_s``
     - —
     - ``imu::q_rad_s``
   * - ``out.r_rad_s``
     - —
     - ``imu::r_rad_s``
   * - ``out.alt_m``
     - —
     - ``baro::h_m``

In code:

.. code-block:: cpp

    ecos::simulation_structure ss;
    ss.add_model("rocket", options.rocket_fmu.string());
    ss.add_model("gps", options.gps_fmu.string());
    ss.add_model("imu", options.imu_fmu.string());
    ss.add_model("baro", options.baro_fmu.string());

    ss.make_connection<double>("rocket::out.lat_deg", "gps::latitude_deg");
    ss.make_connection<double>("rocket::out.lon_deg", "gps::longitude_deg");
    ss.make_connection<double>("rocket::out.alt_m", "gps::altitude_m");
    ss.make_connection<double>("rocket::out.v_north_m_s", "gps::v_north_mps");
    ss.make_connection<double>("rocket::out.v_east_m_s", "gps::v_east_mps");
    ss.make_connection<double>("rocket::out.v_down_m_s", "gps::v_down_mps");
    ss.make_connection<double>("rocket::out.p_rad_s", "imu::p_rad_s");
    ss.make_connection<double>("rocket::out.q_rad_s", "imu::q_rad_s");
    ss.make_connection<double>("rocket::out.r_rad_s", "imu::r_rad_s");
    ss.make_connection<double>("rocket::out.alt_m", "baro::h_m");

    const auto sim = ss.load(std::make_unique<ecos::fixed_step_algorithm>(0.1));
    sim->init("launchSite");

**Specific force** — what an accelerometer actually measures, the sum of the
non-gravitational forces over mass — connects 1:1 as well, since Aetherion
0.14.0 publishes it directly as :math:`\mathbf{f} = (\mathbf{F}_{aero} +
\mathbf{F}_{thrust}) / m`, resolved at the CG in body axes with gravitation
structurally excluded:

.. code-block:: cpp

    ss.make_connection<double>("rocket::out.specificForce_x_m_s2", "imu::f_x_mps2");
    ss.make_connection<double>("rocket::out.specificForce_y_m_s2", "imu::f_y_mps2");
    ss.make_connection<double>("rocket::out.specificForce_z_m_s2", "imu::f_z_mps2");

Before 0.14.0 the plant exposed the ingredients but not the sum, and this host
divided ``out.thrust_N`` and ``out.aero_F{x,y,z}_N`` by ``out.mass_kg`` itself
after every step — which meant the bench asserting that thrust acts along body
:math:`+\hat{x}`. That is the plant's installation geometry to know, and it is
now stated where it is known. The example's configure step tests for the port
rather than for a version string, so a 0.13.x plant is diagnosed precisely.

None of the sensor FMUs carries **sensor data on FMI output variables**:
their outputs are byte streams, exactly like a real receiver's UART, a real
IMU's data registers or a real barometer's shadowed data block. (The BMP390
FMU's ``conversions`` / ``conversions_out_of_rating`` outputs are the one
exception, and they are diagnostics, not data — counters saying whether the
part was operated inside its rated envelope, a side channel real silicon
does not have.)
That keeps the firmware parsers exercised at the byte level — sync characters,
little-endian scaled integers, checksums and all — rather than handing the
flight software convenient floating-point values it would never see on the
vehicle. The IMU frames carry raw register counts; the flight software
converts them to SI with the same ±40 g / ±2000 °/s ``ImuScale`` the FMU
quantized with, standing in for a driver that knows the full-scale ranges it
configured into the part.

The receiver's configuration
----------------------------

The GPS FMU's dynamics envelope is what makes this scenario interesting, so
``rocket_gps_cosim`` writes it explicitly rather than inheriting the FMU's
defaults silently:

.. code-block:: cpp

    launch_site["gps::dynamic_platform"] = -1;     // no platform envelope: COCOM alone
    launch_site["gps::cocom_limits_enabled"] = true;
    launch_site["gps::reacquisition_time_s"] = 2.0;

What that leaves in force is a single mechanism:

* the **COCOM export limits** stop navigation output above 18 000 m *and*
  515 m/s. An AND, which is why a high-altitude balloon and a fast low-altitude
  sled both keep their fix while a sounding rocket does not. Not a
  configuration choice — it is in every receiver you can buy;
* recovery is not instantaneous either: the fix stays invalid for
  ``reacquisition_time_s`` after the vehicle re-enters the envelope, standing
  in for the tracking loops re-acquiring.

The limit is evaluated against *truth*, not against the noisy fix — it
is the vehicle's real motion that breaks carrier tracking, not the receiver's
estimate of it. When it trips, the fix is degraded in place: fix type drops
to ``kNoFix`` so ``UbxEmitter`` clears NAV-PVT's ``gnssFixOK`` flag, satellite
count goes to zero, accuracies inflate — and the frame is still emitted.
Position and velocity fields keep carrying the invalid solution, as on a real
receiver, and consumers are expected to gate on the fix type.
``gps_flight_computer`` does, logs the epoch with its ``fix_type`` column but
without the meaningless position, and reports the window.

The receiver's **velocity error model** is written explicitly too, and here it
is not the FMU's default. Since 2026-11-19 the GPS FMU defaults to per-axis
NED Doppler errors (:ref:`sensor_models`); this host selects the earlier
speed/course model (``gps::velocity_error_model`` = 1) unless given
``--gps-velocity doppler``, because this scenario is Paper 1's case study and
its figures and statistics were made with that receiver. With it a seeded run
reproduces every number bit for bit; under Doppler the positions are still
identical and only the velocity fields differ.

Driving the IMU over SPI
------------------------

The IMU side has no stream to receive. ``gps_flight_computer`` runs the
on-target ``ImuSpiDriver`` against the simulated part, and the sequence is the
one the firmware's IMU task performs:

.. code-block:: cpp

    ImuSpiDriver imu_driver(imu_bus);          // imu_bus: the only host-specific piece
    imu_driver.probe();                        // WHO_AM_I, then CONTROL = FIFO enable | reset

    while (imu_driver.data_ready())            // the part's DRDY line
    {
      const auto result = imu_driver.poll(batch.data(), batch.size());
      // -> reads STATUS + FIFO_COUNT in one 4-byte transfer,
      //    bursts the FIFO port, feeds every byte to ImuPacketParser
    }

``ImuSpiBus`` is the whole difference between running that here and running it
on the STM32: one chip-select-framed transfer, and a read of the data-ready
pin. On the host it wraps :file:`sim/spi_shm`'s controller; on the target it
wraps ``HAL_SPI_TransmitReceive`` between two GPIO writes. The register map,
the FIFO semantics and the byte-level parsing are the same object code either
way — see :ref:`imu_spi_interface` for the part's registers and what the
handshake granularity does and does not model.

Two consequences worth knowing when reading a run:

* ``probe()`` writes ``FIFO_RESET``, so any samples the FMU buffered before
  the flight computer attached are discarded — a driver clearing whatever
  accumulated before it took over. Start the flight computer first (it waits
  for the bus) and nothing is lost.
* the part's FIFO is 16 KiB, about 420 frames or four seconds at 100 Hz. A
  controller slower than that loses whole samples, never framing, and finds
  out through the sticky overflow bit, which the summary line reports.

.. _rocket_gps_ecos_mag:

Driving the magnetometer over I2C
---------------------------------

The magnetometer is the only sensor in this scenario whose bring-up *blocks on
the plant*, and that is what makes it worth having here. The other three parts
are configured and then read. The MMC5983MA has to be **conditioned** first.

Its sensing elements are Wheatstone bridges of anisotropic magneto-resistive
film, and the bridge carries an electrical offset that the datasheet bounds
only at ±0.5 gauss — which is the size of Earth's entire field. A reading
taken without dealing with it is not a slightly noisy field measurement; it is
a field measurement plus an unknown vector of comparable magnitude. The part
provides the way out in hardware: an on-die coil that re-magnetises the film
in either direction. After a SET the field enters the bridges positively,
after a RESET negatively, and the bridge offset — being electrical, not
magnetic — does not flip with it:

.. code-block:: text

   after SET     output = null + H·S + offset
   after RESET   output = null − H·S + offset
                 ⇒  H·S   = (set − reset) / 2      the field
                    offset = (set + reset) / 2 − null

So ``Mmc5983maDriver::calibrate_offset()`` is a five-step handshake, and every
step is a separate I2C transaction with a poll loop between:

.. code-block:: cpp

    Mmc5983maDriver mag_driver(mag_bus);
    mag_driver.probe();     // product ID, software reset, bandwidth, SET,
                            // then: SET → measure → RESET → measure →
                            //       average → SET again → continuous mode

    while (true)
    {
      MagSample sample;
      if (mag_driver.read_sample(sample) == Mmc5983maReadResult::kSample)
      {
        // Status polled, seven data bytes burst, Meas_M_Done acknowledged,
        // null field and the calibrated bridge offset subtracted, converted
        // to microtesla by the same convert_raw_to_si() the IMU path uses.
      }
    }

That final SET is not decoration. Leaving the part RESET produces readings
that are still offset-corrected and still the right magnitude, and every axis
negated — the failure this example is best placed to catch, because a
sign-flipped magnetometer looks entirely healthy in a summary line.

Three consequences worth knowing when reading a run:

* **Start order stops being free.** The other probes only need the bus to
  exist; this one needs the co-simulation to be *stepping*, because the part
  only measures when the master advances it. ``gps_flight_computer`` therefore
  retries the magnetometer probe on ``kMeasurementTimeout`` rather than
  failing, and reports the difference between "not being stepped" and "wrong
  part". A real board never needs that retry.
* **The truth field is host-computed** — the only truth signal in this example
  that still is. It depends on where the vehicle is *and* how it is pointing,
  four plant outputs, and an Ecos connection modifier sees one source variable.
  ``WorldMagneticModel`` maps ``lat``/``lon``/``alt``/date through WMM2025 and
  the host rotates the result into body axes with the plant's
  ``yaw``/``pitch``/``roll``. It was a centred dipole until 2026-09-28, which
  mattered most at exactly this pad: on the equator at the prime meridian, at
  the edge of the region a dipole describes worst. The dipole put the down
  component near **+3 µT**; the real field's is **−16.0 µT**, the other way.
* **The die temperature is wired, the sample rate is not.** ``rocket::out.T_K``
  feeds ``mag::temperature_c`` through a connection modifier, so the part
  reports ambient at its 0.8 °C resolution. The measurement rate is a register
  the flight computer writes, exactly as with the BMP390's ODR.

The magnetometer's own lines from a paced reference run (``--rtf 1``):

.. code-block:: text

   [fc] MMC5983MA identified on I2C (product ID matched), bridge offset +2656/-1690/+1395 LSB (+16.21/-10.31/+8.51 uT) cancelled, measuring at 50 Hz
   [fc] mag      1  t=    0.6 s  b=(  -5.14,  -29.96,   -2.14) uT  |b|= 30.47 uT
   [fc] mag    500  t=  161.8 s  b=(  -5.06,  -27.55,   +0.90) uT  |b|= 28.03 uT
   [fc] 574 MMC5983MA measurements read over 2368 I2C transactions (0 failed)
   [fc] field magnitude 27.191 to 30.5587 uT over the flight (1/r^3 falloff with altitude)

The bring-up line is the one to read. **That part was born with a bridge
offset of +16.2 / −10.3 / +8.5 µT** against a field of about 30 µT. The driver
measured it and removed it before reporting anything, which is why the samples
that follow are a field and not a puzzle.

The offset is drawn afresh each run from the datasheet's ±0.5 gauss tolerance,
so it is not a fixed property of the part and neither is the damage it would
have done: the run above would have been ~28° out, an earlier one with a
larger offset ~65°. What is fixed is the order of magnitude — an offset
comparable to Earth's field, and a heading error in the tens of degrees.

One modelling limit is worth stating plainly: ``sim/i2c_shm`` carries one
peripheral per bus, so the BMP390 and the MMC5983MA sit on **two separate
simulated buses** here, where a real board would put both on I2C1 at 0x76 and
0x30. Multi-drop addressing is the one thing about driving two I2C parts that
this example does not exercise.

Results
-------

``plot_results.py`` (matplotlib) renders the four CSVs — the truth log and
the flight computer's fix, IMU-sample and baro-sample logs — into the figures
below:

.. code-block:: console

   $ python plot_results.py       # reads results/, writes plots/

Every figure is stamped with the receiver configuration that produced it —
``rocket_gps_cosim`` writes a ``.config`` sidecar next to the truth log and
``plot_results.py`` puts it at the foot of each plot. The GPS figures below
are meaningless without it: the same script run against ``--no-cocom`` output
produces plots that look identical in form and say the opposite thing, and a
PNG detached from its caption has no other way to tell you which it is.

.. figure:: /_static/rocket_gps_ecos/trajectory_3d.png
   :width: 100%
   :alt: Two 3-D panels in a local east/north/up frame — the whole 543 km by 237 km flight with a small cluster of GPS fixes at the origin, and a magnified view of the first 41 s where those fixes are resolvable

   The flight in space, and the fraction of it the receiver navigated. Every
   other GPS figure on this page plots against time, where the dropout is a
   shaded band of a certain width. Here it is a *distance*: the flight
   computer's entire GNSS record is the stub at the origin — 21 km downrange,
   18 km up — of a trajectory that runs 543 km downrange and 237 km up inside
   the 200 s window. Stage 1 separation, the 94 s coast, stage 2 ignition and
   burnout all happen in the unnavigated part.

   Hence two panels: on the overview the navigated portion is 4 % of the track
   and about twenty pixels wide, so it cannot be drawn as a distinguishable
   segment — the fix cloud marks its own extent instead, and the magnified
   panel is where the 312 fixes are actually separable from the truth line
   they sit on.

   The north axis is drawn even though nothing happens on it. Scenario 17
   launches due east from the equator and never manoeuvres, so the whole flight
   lies in one plane to within **0.05 m over 543 km** — and an axis carrying
   5 cm of data cannot be auto-scaled, or matplotlib magnifies the numerical
   dust into a cross-range wander that is not there. It is fixed to a share of
   the downrange extent and annotated with the real figure, on the principle
   that the honest thing to do with an empty dimension is show that it is empty
   rather than quietly project it away.

.. figure:: /_static/rocket_gps_ecos/gps_availability.png
   :width: 100%
   :alt: Two panels, altitude and speed against time on log axes, with the COCOM thresholds marked and everything past 31 s shaded as a no-fix window

   Altitude and speed against the export thresholds, with every epoch the
   receiver reported no solution shaded. The **AND** is the whole point: the
   vehicle passes 515 m/s at t = 10.1 s and nothing happens, because it is
   only 2 km up; the fix goes when it crosses 18 km at t = 31.2 s already
   doing 2 km/s, and from there both conditions hold to the end of the flight.
   That is why the answer is 31.2 s and not 10.1 s.

.. figure:: /_static/rocket_gps_ecos/altitude_vs_time.png
   :width: 100%
   :alt: Altitude vs time: truth line with decoded GPS fixes over the first 31 s only, the rest of the flight shaded as a no-fix window

   Truth altitude and the fixes the flight software decoded. The fixes stop at
   18 km and the shading takes over for the remaining 169 s — the same story as
   the figure above, told in the data the flight software actually received
   rather than in the limits that produced it.

.. figure:: /_static/rocket_gps_ecos/velocity_vs_time.png
   :width: 100%
   :alt: Speed over ground vs time, truth and UBX-reported gSpeed over the first 31 s, staging marker

   Speed over ground: truth vs. the NAV-PVT ``gSpeed`` field the parser
   recovered. The receiver goes quiet at 1.6 km/s, well before staging, and
   never sees the 8 km/s the vehicle reaches on stage 2.

.. figure:: /_static/rocket_gps_ecos/gps_error.png
   :width: 100%
   :alt: Horizontal and vertical decoded-fix error vs truth over the 31 s of available fixes, rolling RMS on the expected sigma lines

   Decoded-fix error against truth: every fix as a faint point, with a 10 s
   rolling RMS over it. One panel per component, because the two have different
   scales and whichever was drawn second simply hid the other.

   The RMS lines are the check. ``GpsNoiseConfig`` injects 1.5 m 1-sigma
   independently into north and east, so the *magnitude* of the horizontal
   error has RMS :math:`1.5\sqrt{2} = 2.12` m; vertical is a single axis at
   3 m. Both lines sit on those values — the error the flight software sees is
   *exactly* the error that was injected, with no distortion added by the
   encode/transmit/parse chain. Note the x-axis: this is the 31 s of fixes the
   export limits leave, and it is the whole of what a COCOM-limited receiver
   gives you to characterise.

   What this figure cannot say is whether the error is *white*: the receiver
   model's default is, but its realistic configuration (``--gps-errors
   correlated``) puts most of the same RMS into a term with a 100 s
   correlation time, which 31 s of fixes could not resolve. The F-16 trim
   page's GPS figure asks that question on a flight long enough to answer it
   (:ref:`f16_trim_ecos_cosim`).

.. figure:: /_static/rocket_gps_ecos/imu_specific_force.png
   :width: 100%
   :alt: Body-X specific force vs time: truth line with decoded accelerometer samples overlaid, staging marker, zero during coast

   Body-X specific force: truth (thrust + aero over mass) vs. the samples the
   flight software burst out of the part's FIFO and converted from raw
   register counts. The whole Scenario 17 profile is legible in it — stage 1
   from 54 m/s² up to 125 m/s² as propellant burns off, **exactly zero through
   the 94 s coast**, stage 2 lighting at 131.8 s and climbing to 265 m/s² at
   burnout, then zero again. Free fall reads zero because an accelerometer
   does not sense gravity. This figure is from the *default* run, the
   COCOM-limited one: the receiver is dark for 169 of these 200 s, including
   all of stage 2, and the SPI sample stream is entirely indifferent to that —
   which is rather the point of carrying an IMU.

.. figure:: /_static/rocket_gps_ecos/imu_body_rates.png
   :width: 100%
   :alt: Body angular rates vs time: truth p/q/r lines with decoded gyroscope samples, damped pitch oscillation during boost

   Body rates: the damped pitch-rate oscillation during atmospheric flight is
   tracked by the decoded gyro-Y samples; the horizontal banding in the
   sample cloud is the gyroscope's LSB quantization (1 count ≈ 0.0011 rad/s
   at ±2000 °/s full scale) resolving the configured noise floor —
   register-level realism the flight software has to live with on the real
   part too.

.. figure:: /_static/rocket_gps_ecos/baro_pressure.png
   :width: 100%
   :alt: Static pressure vs time, log scale: BMP390 conversions riding the ISA curve down to the part's range floor

   The BMP390 channel: compensated pressure decoded by the on-target
   ``Bmp390Driver`` over the simulated I2C bus, against the ISA pressure at
   the true altitude. The samples are produced by *inverting the real Bosch
   compensation polynomial* in the FMU and recovered by running it forward in
   the driver, with the calibration coefficients travelling as the 21 NVM
   bytes a physical part serves — so agreement here is agreement between two
   executions of the same arithmetic across a register interface, not between
   a model and its copy. The flatline is the reference part's ADC bottoming
   out near 105 hPa.

.. figure:: /_static/rocket_gps_ecos/baro_altitude.png
   :width: 100%
   :alt: Pressure altitude from BMP390 samples against true altitude, flatlining near 16 km as the rocket continues to climb

   The same samples inverted through the ISA, which is what flight software
   does with a static-pressure measurement. The altimeter is honest to
   ~16 km and then stops being an altimeter while the vehicle climbs another
   220 km — the barometric equivalent of the GPS figure's COCOM cut-off, and
   the reason a launch vehicle carries all three sensors at once. Each sample
   is timestamped from the part's own ``SENSORTIME`` counter, read in the
   same shadowed burst as the data registers.

.. figure:: /_static/rocket_gps_ecos/mag_body_field.png
   :width: 100%
   :alt: Three body-axis magnetic field components against time, decoded MMC5983MA samples riding on the truth curves, staging marker at 37.4 s

   The magnetometer channel: body-frame field decoded by the on-target
   ``Mmc5983maDriver`` over the simulated I2C bus, against the field the FMU
   was handed. The three axes are doing three different things — body Y
   carries almost the whole field because the vehicle flies due east across a
   mostly-northward one, while X and Z hold the small residue as it pitches
   over — which is exactly the geometry a swapped axis or a sign error would
   destroy, and exactly what a magnitude plot would hide. The constant gap
   between samples and truth is the simulated part's **hard iron**: a real
   field the installation adds, which no amount of SET/RESET removes.

.. figure:: /_static/rocket_gps_ecos/mag_magnitude.png
   :width: 100%
   :alt: Two panels — total field intensity falling from about 32 to 28 microtesla over the flight, and the direction error a skipped calibration would have caused, rising from 48 to 57 degrees

   Top: total intensity, the near-rotation-invariant quantity, so this panel
   is about the flight rather than the attitude — **31.8 µT on the pad to
   28.2 µT at 236 km**, weakening as the vehicle climbs and shifting as it
   flies some 540 km east (4.9° of longitude) across the real field's
   structure.

   Bottom: what skipping the SET/RESET calibration would have cost, drawn
   from the same samples with the measured bridge offset added back — **48–57°
   on this run**, and tens of degrees on any run, since the offset is redrawn
   each time from the datasheet's ±0.5 gauss tolerance. The first version of
   this figure plotted the uncalibrated
   *magnitude* and the two curves nearly coincided — which is true, and is
   precisely why magnitude is the wrong place to look: adding an offset the
   size of Earth's field to a field that size barely changes the length of the
   vector while swinging its direction most of a right angle. Heading is what
   a magnetometer is for, so the angle is the honest measure of the damage.

One detail matters when comparing fixes against truth: the Ecos master
propagates connections *between* steps, so the fix emitted at the end of step
*k* carries the truth sampled at the end of step *k−1* — one communication
step (0.1 s) of transport delay, just like a real receiver's navigation-epoch
latency. At 7 km/s that step is ~700 m of along-track motion. The flight
computer therefore stamps fix *k* with ``nominal_time_s`` = (*k* − 1) × 0.1 s,
the time its content is valid for, and the error plot compares each fix with
the truth at that stamp. (Logs written before that stamp was corrected say
*k* × 0.1 s, one step late — Aetherion's replay measured it as a 17 m lag on
the F-16. ``plot_results.py`` recognises them from the intercept of stamp
against ``fix_index`` and aligns them the same way.) (The IMU plots need no such
realignment: the truth CSV's ``f_x/f_y/f_z`` columns are the ``imu::`` input
variables themselves — already the zero-order-held, one-step-delayed value
the FMU actually sampled.)

Implementation notes
--------------------

Where the FMI plumbing lives
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

None of the sensor FMUs implements the FMI interface itself. Each ``fmu_main.cpp``
derives one class from ``fmu4cpp::fmu_base``, registers its variables by name
and implements ``do_step()``; the vendored fmu4cpp export layer
(:file:`vendor/fmu4cpp/`) supplies the entry points, and ``generateFMU()``
(:file:`cmake/generate_fmu.cmake`) generates ``modelDescription.xml`` by
loading the freshly built shared library and asking it to serialise its own
variables.

That removes two whole classes of hazard the FMU loader Ecos uses (`fmi4c
<https://github.com/Ecos-platform/fmi4c>`_) is strict about, and which a
hand-written export had to handle by hand:

* fmi4c resolves the **complete FMI 2.0 export table** up front and refuses to
  load a binary that omits any function — including the state-management and
  derivative functions whose capability flags are ``false``. fmu4cpp exports
  the full table unconditionally, so there are no stubs to forget.
* the model description and the binary can no longer disagree. The GUID is
  derived from the model metadata rather than pasted into two files, and
  ``fmi2Instantiate`` still rejects a mismatch, so a stale archive fails loudly
  at load time instead of running against the wrong variable list. (fmi4c's XML
  parser, ezxml, also rejects ``--`` inside XML comments — legitimately, per the
  XML specification — which used to constrain the hand-written
  ``model_description.xml`` comment style. Generated descriptions carry no
  comments at all.)

Both are good conformance pressure: any strict FMI master would be within its
rights on either count.

Ecos on Windows, cross-drive paths
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``simulation_structure::add_model`` has a ``std::filesystem::path`` overload
that internally converts the path with ``std::filesystem::relative()``. On
Windows that yields an *empty* path when the FMU lives on a different drive
than the working directory (e.g. FMU on ``C:``, build tree on ``D:``), so the
example passes plain absolute-path *strings*, which Ecos' file resolver
handles as-is.

.. _rocket_gps_ecos_pacing:

Pacing: why ``--rtf 1`` matters to the IMU
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Unpaced (the default, ``--rtf 0``) this co-simulation is not uniformly fast:
powered, in-atmosphere flight costs real time — DAVE-ML aero table lookups on
every implicit Radau stage — while thin air and coasting are cheap, so parts of
the run go far faster than others. The IMU FMU keeps latching ten samples per
step throughout, and where the master accelerates it can outrun the flight
computer's poll loop by more than the loop recovers from: a measured unpaced
run overran the part's 16 KiB FIFO and lost a few hundred samples out of
20 010. The sticky overflow bit reported it, and the frames that survived were
still frames — whole ones, correctly parsed — because the FIFO never accepts a
partial write.

That is worth seeing once, because it is a genuine property of the design: a
FIFO decouples a consumer from a producer *up to its depth*, and past that a
slow consumer loses samples and is told so. It is also an artifact of the
simulation, not of the system under test — on a vehicle the plant is the real
world and cannot outrun anything. ``--rtf 1`` removes it, and the reference run
above is lossless.

Two things about the shutdown path fell out of chasing that down, and both are
fixed rather than tolerated. ``terminate()`` now waits (bounded, and abandoned
if nobody is on the bus) for a controller to drain the FIFO before the
peripheral powers down — a real part answers chip select until the board loses
power, so the sample stream should end where the simulation does, not wherever
the last poll landed. And the flight computer drains its UDP socket after the
loop exits, since the IMU powering down is what ends that loop while the last
NAV-PVT datagrams are still queued in the kernel. Before those, an unpaced run
truncated both streams several seconds early and dropped 78 GPS epochs.

Two ways to measure your own logging instead of your system
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Both of these were found by looking at a figure and asking why a number was
the value it was, and both had produced entirely plausible-looking output.

**The truth log was quantised at 6.4 m.** Ecos' ``csv_writer`` formats reals
with a default-configured ostringstream — six decimal places. For metres that
is sub-micron and fine; but geodetic position is an angle, and six decimals of
an angle is a length on the ground. The rocket reported *radians* at the time,
where the sixth decimal is 6.4 m. The decoded-fix error figure was therefore
comparing 1.5 m-noise fixes against a reference rounded to four times that,
and its horizontal RMS read 2.81 m instead of 2.12 m — the excess being
exactly the :math:`6.37/\sqrt{12} = 1.84` m RMS of uniform rounding on the
longitude axis, the latitude axis being unaffected because Scenario 17
launches from the equator and its latitude rounds to zero cleanly.

Aetherion 0.13.0 later moved those ports to degrees, where the same sixth
decimal is 0.11 m and the rounding would contribute 3.2 cm RMS — 0.02% of the
error figure rather than a third of it. So the defect that motivated the
paragraph below is largely gone at the source, which is the more interesting
half of the story: the two fixes are independent, and only one of them had to
be right for the *number* to come out. What the log-side fix still buys is
that the reference a measurement is judged against carries no avoidable noise
of its own, at any unit the plant may report next.

``rocket_gps_cosim`` now writes the truth log itself, at
``max_digits10`` precision, through a small ``TruthLogger`` — it already read
every one of those properties each step for the specific-force computation, so
this costs nothing and puts the format under the example's control. The header
and separator deliberately match ``csv_writer``'s, so nothing downstream
needed a special case.

**No-fix epochs carried numbers that were not measurements.** A real receiver
keeps filling NAV-PVT's position and velocity fields through a dropout, and
``UbxParser`` faithfully decodes whatever is in them — but with the envelope in
force that is 2000 epochs of meaningless coordinates in the log, one
``read_fixes`` filter away from being plotted as a trajectory. The flight
computer now writes those epochs with **empty** position fields: the row
survives, because its index carries the time mapping and ``fix_type`` marks the
outage, but there is no data in it to misread.

Timing model
~~~~~~~~~~~~

One NAV-PVT frame is emitted per communication step, so the flight computer
maps *epoch* index → simulation time when logging (``--fix-period``, default
0.1 s). Epoch, not fix: the receiver keeps emitting through a dynamics-envelope
dropout, so counting only valid fixes would shift every later timestamp by the
length of the outage. When the master runs faster than real time, wall-clock
arrival times are meaningless; the index mapping is exact as long as no
datagram is dropped, and the summary line makes loss visible (decoded counts
vs. the master's step count). IMU samples carry the simulation clock in their
payload instead, so their timestamps come straight off the wire — which is
also what makes the SPI path timing-insensitive: a controller that polls late
gets older samples, correctly stamped, not wrong ones. ``--rtf 1`` runs the
co-simulation paced to the wall clock, which makes the streams realistic
enough to demo live consumers.

A real IMU samples far faster than a 10 Hz co-simulation step, so the IMU FMU
buffers ``round(step × sample_rate_hz)`` frames per ``fmi2DoStep`` (default
100 Hz → 10 frames per step), each with a fresh noise draw and its own
timestamp. The truth inputs are zero-order-held across the step — the master
only exchanges variables at communication points — which is the honest
equivalent of oversampling a plant that is itself only resolved at the
communication rate. Decoupling the controller's poll rate from the sample rate
is exactly what the part's FIFO is for, on silicon and here alike.

The IMU on the same truth bus
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The IMU FMU follows the pattern the GPS FMU established — truth in over FMI,
sensor-realistic bytes out the side channel — the BMP390 FMU carries it onto
a register-accurate I2C part, and the same pattern extends to any further
sensor (the magnetometer): a noise model and an emitter under
``modules/sensors/include/Hemerion/<sensor>/fmu/``, an on-target parser next
to the driver code, and a round-trip unit test proving the two stay
byte-compatible. The wire format is deliberately *not* UBX: the
Hemerion IMU frame has its own sync bytes (``0xA5 0x5A``), so an interleaved
GPS/IMU byte stream can never desync one parser into the other's frames, and
the payload is raw register counts — scale (±40 g, ±2000 °/s) is
*configuration* both ends know, exactly as with real silicon, not wire data.

What it does *not* share is the transport, and that boundary is drawn at the
part rather than at the FMU. An FMU models one physical component, and an IMU
chip genuinely is a sensing element *and* an SPI peripheral — one part number,
one datasheet. Splitting those into two FMUs would need a byte-stream variable
between them, which FMI 2.0 does not have (FMI 3.0's ``Binary`` type would,
but Ecos imports through fmi4c on the 2.0 path this example runs), and would
quantize the FIFO's contents to communication points for no gain.

So the separation lives one level down, in code the FMU composes rather than
contains:

* ``ImuSpiSlave`` is the datasheet — registers, FIFO, shift register — and
  names no transport;
* ``SpiPeripheralEndpoint`` (:file:`sim/spi_shm/`) is the board — bus naming,
  segment lifecycle, the service thread — and names no sensor. It binds a
  device model duck-typed through the ``SpiShiftable`` concept, so any future
  SPI part gets onto a bus by declaring a member;
* ``fmu_main.cpp`` is the part number: which device model, on which bus, plus
  the FMI variables and the physics feeding it. It mentions no shared-memory
  type at all.
