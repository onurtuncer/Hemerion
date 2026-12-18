.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _api-sensors:

=======
Sensors
=======

``hemerion::sensors`` is the largest module and the one with the most regular
shape. Four sensor families are built — IMU, barometer, magnetometer and GPS
— and, GPS aside, they are all the same six pieces in the same arrangement. Reading one stack teaches the others.

The shared shape
================

.. list-table::
   :header-rows: 1
   :widths: 24 16 60

   * - Piece
     - Tier
     - What it is
   * - ``*_types.h``
     - both
     - ``XRawSample`` (register counts as read off the part), ``XSample``
       (the same quantity in SI units), ``XScale`` (the sensitivity relating
       them), and the conversion error enum.
   * - ``*_conversion.h``
     - both
     - ``convert_raw_to_si()``: the one function that applies a scale. Pure,
       allocation-free, and the same code on target and in the simulator.
   * - ``*_packet.h``
     - both
     - The Hemerion wire protocol for shipping raw samples off a board:
       framing constants and a streaming parser that consumes one byte at a
       time.
   * - ``*_registers.h`` / ``*_protocol.h``
     - both
     - The part's register map, transcribed from its datasheet. The single
       source of truth for the driver and the simulated part alike.
   * - ``*_driver.h``
     - on-target
     - The bring-up and read sequence, over an *injected* bus interface. This
       is the code that runs on the STM32H743.
   * - ``fmu/``
     - host-only
     - The simulator side: an error model that turns truth into realistic
       counts, and either a packet emitter or a simulated part that answers a
       bus.

Two ways a sensor is simulated
==============================

The ``fmu/`` half comes in two flavours, and the difference matters when
reading these pages.

A **signal-level** simulator (the generic barometer and magnetometer FMUs,
and the GPS one) applies a noise model to truth, quantizes the
result to register counts, and emits a framed packet over UDP. What is
exercised is the wire protocol and the conversion, not the driver.

A **register-accurate** simulator (BMP390, MMC5983MA, and the IMU's SPI part)
goes further: it implements the part's actual register file and answers a
simulated bus, so the real on-target driver performs its real bring-up
sequence — chip ID check, soft reset, calibration NVM read, oversampling
configuration, data-ready polling, burst read — against it. This is what makes
a co-simulation a test of the driver rather than merely of the maths, and it is
why those parts have both a ``*_i2c_slave.h`` and a ``*_measurement_model.h``.

The measurement model of a register-accurate part is, by construction, the
inverse of the driver's compensation: it takes a truth value and produces the
raw words that would compensate back to it. Following the BMP390 all the way
round shows what that buys — the loop closes, and every box on the right-hand
side is the same code that runs on the STM32:

.. graphviz::
   :align: center
   :caption: A register-accurate sensor round trip. The simulator encodes
             truth into the words real silicon would have produced; the
             firmware decodes them back. What is being tested is the whole
             right-hand side, not just the arithmetic.
   :alt: A truth altitude enters the BMP390 measurement model, which applies
         the atmosphere and error model and the inverse compensation to
         produce raw conversion words. Those are served from the simulated
         part's register file over the shared-memory I2C bus to Bmp390Driver,
         which reads them and runs the datasheet compensation to recover a
         BaroSample in pascals and degrees Celsius, agreeing with the original
         truth to within the modelled error.

   digraph sensor_roundtrip {
       bgcolor="transparent"
       rankdir=LR
       node [shape=box style="rounded,filled" color="#41597a" fontname="Helvetica"
             fontsize=10 margin="0.16,0.09"]
       edge [color="#41597a" fontname="Helvetica" fontsize=9]

       subgraph cluster_host {
           label="host-only (fmu/)"
           fontname="Helvetica"
           fontsize=10
           color="#9aa7b5"
           style=dashed
           truth [label="truth altitude\nfrom the plant model" fillcolor="#eef3f8"]
           model [label="Bmp390MeasurementModel\natmosphere + error model\n+ inverse compensation" fillcolor="#eef3f8"]
           slave [label="Bmp390I2cSlave\nregister file, drdy, status" fillcolor="#eef3f8"]
       }

       subgraph cluster_target {
           label="same object code as on the STM32H743"
           fontname="Helvetica"
           fontsize=10
           color="#9aa7b5"
           style=dashed
           driver [label="Bmp390Driver\nbring-up + burst read" fillcolor="#d6e4f2"]
           comp   [label="Bmp390Compensator\ndatasheet 8.4" fillcolor="#d6e4f2"]
           sample [label="BaroSample\nPa, degrees C" fillcolor="#d6e4f2"]
       }

       bus [label="simulated I2C bus\nsim/i2c_shm" shape=box style=filled fillcolor="#e6e6e6"]

       truth  -> model  [label="  h [m]"]
       model  -> slave  [label="  raw 24-bit words"]
       slave  -> bus
       bus    -> driver [label="  register reads"]
       driver -> comp
       comp   -> sample
       sample -> truth  [label="  agrees to within\l  the modelled error\l"
                         style=dashed constraint=false color="#7a8a9a"]
   }

Shared across the families
==========================

One piece is not per-family: the clock a simulated part keeps.

Every sensor FMU used to stamp its samples with the master's own time, so the
whole complement shared one perfect clock — a 100 Hz part produced samples
exactly 10 000 µs apart, forever, in lockstep with a 25 Hz part and a 10 Hz
one. No real complement is like that, and a filter that fuses the streams is
being handed an alignment it will not get on hardware. ``SensorClock`` gives
each part its own oscillator instead: a rate error drawn once per run, whose
effect accumulates and so slides the streams against each other over a long
flight, and a per-sample jitter that does not accumulate. Both default to zero,
which is the perfect clock the FMUs have always had.

.. doxygenfile:: Hemerion/sensor_clock.h

The other shared piece is *when* a bus part starts sampling. The IMU, BMP390
and MMC5983MA are brought up by the flight computer, a separate process on the
wall clock; if the co-simulation was already stepping, the step each bring-up
command landed in -- and so the conversion phase, and which plant state each
conversion sampled -- depended on wall-clock timing rather than on the seed.
``PartBringUpGate`` holds each part's first step until its controller has
brought it up, so every bring-up command takes effect at t = 0, and
``FreeRunningSchedule`` runs the part's conversions on a grid in simulation
time from there. A timeout of 0, every FMU's default, does not hold.

.. doxygenfile:: Hemerion/part_bring_up.h

Sensor families
===============

.. toctree::
   :maxdepth: 2

   sensors_imu
   sensors_baro
   sensors_mag
   sensors_gps

.. seealso::

   :doc:`/explanation/sensor_models` covers the physics and error models behind these
   types in narrative form; this reference covers their interfaces.
