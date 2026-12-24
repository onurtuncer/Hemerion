.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _howto_measure_filter_timing:

How to measure the filter's time on the target
==============================================

``apps/gnc_timing`` runs ``NavigationFilter`` on the STM32H743 at the
firmware's rates and times every 4 ms step. Use the board for cycles and Renode
to compare two builds.

Build
-----

.. code-block:: bash

   cmake --preset renode-h743
   cmake --build --preset renode-h743 --target gnc_timing

On the board
------------

#. Flash ``build/renode-h743/apps/gnc_timing/gnc_timing.hex`` to a
   NUCLEO-H743ZI2 with STM32CubeProgrammer.
#. Open the ST-LINK serial port at 115200 baud and press reset.
#. Read the ``max`` figures. A step has 1 920 000 cycles at 480 MHz.

The first line must say ``core_hz=480000000``. Every ``CHECK`` line must end in
``rejected=0 too_old=0 predict_failures=0``; otherwise the filter did not work
and the times mean nothing.

In Renode
---------

Use Renode 1.16 or later:

.. code-block:: bash

   python3 scripts/run_gnc_timing.py --renode /path/to/renode

It takes about five minutes. The figures are **instructions, not cycles**.

.. warning::

   Renode 1.15.3 computes ``vmaxnm.f64`` wrongly. The filter uses it, and every
   prediction fails there.

Change the history or the replay budget
---------------------------------------

.. code-block:: bash

   cmake --preset renode-h743 -DHEMERION_GNC_TIMING_HISTORY=128 \
       -DHEMERION_GNC_TIMING_REPLAY=3

Latencies that do not fit the history are left out. A replay budget of 0
re-runs a late fix in one step.

See also
--------

* :ref:`gnc_target_timing` for the results and what follows from them
