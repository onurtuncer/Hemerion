.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _sensor_wire_protocol:

Sensor wire protocol and interface index
========================================

The byte-level framing every sensor FMU emits and every on-target parser
consumes, and where the declarations behind each sensor are documented. For why
the models are built this way, read :ref:`sensor_models`.

The Hemerion sensor wire protocol
---------------------------------

The GPS FMU speaks real UBX; the other three share a minimal binary framing
that deliberately follows the same shape as UBX — sync bytes, message id,
little-endian length, payload, two-byte Fletcher checksum — so each parser
mirrors the proven ``UbxParser`` structure:

.. code-block:: text

   offset  size  field
        0     1  sync1
        1     1  sync2
        2     1  message id (0x01 = raw sample)
        3     2  payload length, little-endian
        5     n  payload (int32 register counts + uint64 timestamp_us)
      5+n     2  checksum ck_a, ck_b (UBX-style Fletcher over id + length + payload)

Each sensor uses **distinct sync bytes** (IMU ``A5 5A``, baro ``B7 7B``,
mag ``D1 1D``, vs. UBX's ``B5 62``), so an interleaved
multi-sensor byte stream can never desync one parser into another's frames.
Payload lengths differ per sensor: 32 bytes for the IMU (6 × int32 counts),
16 for the barometer (pressure + temperature), 20 for the magnetometer
(3 × int32 counts) — each
followed by the uint64 sample timestamp in microseconds, carried from the
*sender's* clock.

Two properties are shared with real silicon by design:

* **Scale is not on the wire.** The driver knows the full-scale range it
  configured and applies ``convert_raw_to_si()`` with the matching scale
  struct — the same values the noise model quantized with (exposed via each
  model's ``scale()`` accessor).
* **Unknown message ids are checksummed and skipped**, not buffered, so a
  stream carrying future message types doesn't desync today's parser.

Each ``<sensor>_packet_emitter`` is the stateless inverse of the
corresponding parser; per-sensor round-trip tests
(``modules/sensors/test/``) feed the emitter's output back through the real
parser to prove the two stay in sync.

Interface reference
-------------------

The declarations behind everything above are documented once, in the
:ref:`API reference <api-sensors>`, and cross-referenced from here rather than
repeated:

.. list-table::
   :header-rows: 1
   :widths: 26 74

   * - Sensor
     - Reference page
   * - IMU
     - :doc:`/reference/api/sensors_imu` — sample types, SPI register map, driver, and the
       simulated part with its FIFO.
   * - Barometer
     - :doc:`/reference/api/sensors_baro` — the part-independent layer and the full BMP390
       stack, driver and simulator both.
   * - Magnetometer
     - :doc:`/reference/api/sensors_mag` — the part-independent layer and the MMC5983MA
       stack, including bridge-offset calibration.
   * - GPS
     - :doc:`/reference/api/sensors_gps` — fix types, the NMEA and UBX parsers, and the
       receiver noise and dynamics models.

:doc:`/reference/api/sensors` explains the shape all four share, and
:doc:`/reference/api/sim` documents the simulated buses the register-accurate parts answer
on.
