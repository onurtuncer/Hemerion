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
