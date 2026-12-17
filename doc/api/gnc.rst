.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _api-gnc:

===
GNC
===

``hemerion::gnc`` is the flight navigation filter: a fixed-size,
single-precision invariant EKF that keeps its covariance as a square-root
factor. The estimator mathematics -- state propagation, transition matrix and
process noise, measurement models, retraction -- is not written here. It comes
from Aetherion as generated C, together with a configuration hash, and this
module is the hand-written skeleton around it: it owns the numerical form of
the covariance and the hash gate that refuses golden vectors made for another
configuration.

No heap, no exceptions, no recursion; the module is in the on-target firmware
tier described in :ref:`api-layering`.

Square-root filter
==================

.. doxygenfile:: hemerion/gnc/sqrt_filter.h

Geodesy
=======

WGS-84 and US Standard Atmosphere 1976 helpers the measurement preprocessing
needs: geodetic to ECEF, the NED and Earth-rotation rotations, and pressure
altitude. Double precision; the filter itself stays in single precision.

.. doxygenfile:: hemerion/gnc/geodesy.h

Launch-centred inertial frame
=============================

The frame the filter runs in, and the conversion of GNSS fixes, initial states
and initial uncertainties into it. Each function matches its counterpart in
Aetherion's replay harness to the round-off of the arithmetic; the unit test
``gnc.conversions`` holds the two together.

.. doxygenfile:: hemerion/gnc/lci_frame.h

Navigation filter
=================

The square-root filter fed in real time: IMU samples as they arrive and
measurements by their validity time. A measurement that arrives after the
filter has passed its time -- a GNSS fix, behind by the receiver's latency --
rewinds to a stored snapshot and replays, so the estimate does not depend on
arrival order.

.. doxygenfile:: hemerion/gnc/navigation_filter.h


Navigation faults
=================

The innovation gate's sensor-health account (consecutive and total gated
measurements per sensor) reported as warnings into the fault registry.

.. doxygenfile:: hemerion/gnc/navigation_faults.h
