.. ------------------------------------------------------------------------------
.. Project: Hemerion
.. Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------


.. _adr_0002:

ADR-0002: A driver in the same process calls the simulated part directly
========================================================================

:Status: Accepted, implemented
:Date: 2027-01-02
:Companion: Aetherion ADR-0025, "Plant FMUs a hundred times faster than real time"

Context
-------

The simulated I2C and SPI buses hand every transaction from the driver's thread to a service thread of the sensor FMU and
back, through shared memory. Both sides wait by yielding the processor. Aetherion's PX4 bridge loads the sensor FMUs and the
GNC FMU with their drivers into one process. There, 91 % of the system time of that process went into ``sched_yield``, about
42 000 calls per second. Since the plant became fast, this was the largest part of the loop that is ours.

Decision
--------

* The peripheral leaves a function in the shared region, together with the identity of its process. A controller in that
  process calls it in its own thread. Any other controller uses the handshake as before.
* The identity is the process id and the start time. The id alone is not enough: two containers that share
  :file:`/dev/shm` can both run process 1.
* ``stop()`` returns only when no call is under way and none can start, so the part may be destroyed afterwards.
* The bytes, the bus events and the lock of the part are the same either way. The part cannot tell which thread it is.
* Both bus protocols are now version 2. Sensor and GNC FMUs have to come from the same build, as before.

Evidence
--------

200 s of F-16 flight with unmodified PX4 SITL in turbulence of 1e-3, steps of 4 ms, as fast as it goes on a cloud machine with
two cores. Two runs each, in turn:

.. list-table::
   :header-rows: 1
   :widths: 40 20 20 20

   * - Bus
     - Computing
     - Real time
     - System time of the bridge
   * - Service thread
     - 26.0 s, 25.2 s
     - 7.7, 7.9 times
     - 15.1 s, 14.2 s
   * - Direct call
     - 20.6 s, 19.3 s
     - 9.7, 10.3 times
     - 1.1 s, 1.0 s

Every flight passes its checks. The logs of both versions are equal until PX4 takes over the controls. After that, two runs of
the same version differ as well.

Alternatives
------------

* **Sleep and be woken** (a futex on the phase word). It was built and measured: 33.6 s. Waking a thread on another core takes
  longer than the yields. With a short spin before the sleep it was 26.9 s, no better than before.
* **Fewer transactions**, by reading more in one burst. That would change the driver that flies on the target.

Consequences
------------

* A thread that calls a driver must not hold the lock of the part behind it. None does.
* Two processes, such as the Ecos examples with a separate flight computer, run as before.
* What remains is mostly PX4, which spends 14 s of its 20 s of processor time in the operating system.
