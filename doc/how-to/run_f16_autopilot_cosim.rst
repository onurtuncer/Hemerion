.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _f16_autopilot_ecos_howto:

How to build and run the F-16 autopilot check-cases (``examples/f16_autopilot_ecos``)
=====================================================================================

Build and run the four closed-loop autopilot check-cases (13.1 to 13.4) and
verify them. For the loop itself, the sensor rates and the measured responses,
read :ref:`f16_autopilot_ecos_cosim`.

Running and building
--------------------

Two terminals, from ``build/examples-native/examples/``:

.. code-block:: console

   $ ./f16_trim_ecos/f16_flight_computer            # terminal 1 — the "STM32" side, reused
   $ ./f16_autopilot_ecos/f16_autopilot_cosim --case 13.3   # terminal 2 — the closed loop

The trim example's pacing caveat applies unchanged to the polled I2C parts
(``--rtf 1`` if their sample counts matter).

Building needs the ``examples-native`` preset and an **Aetherion ≥ 0.18.0**
install for both ``F16Plant.fmu`` and ``F16Autopilot.fmu`` (``AETHERION_ROOT``
if not in a default location; ``--f16`` / ``--ap`` override at runtime).
Configure reads the ports this example binds out of both archives rather
than trusting a version string. The 0.14.1 autopilot FMU exposes **no
parameters** — ``circlePoleSW`` is baked off, which is why NESC cases 15 and
16 (the circumnavigations) are not rows in the ``--case`` table.

Verifying
---------

``verify_trajectory.py`` makes two kinds of check. The NESC-reference
envelope works as in :ref:`f16_trim_ecos_cosim` — participants' own
disagreement as the slack, unequal windows handled by per-sample coverage.
New here is **the commanded response**, which the envelope alone cannot
carry: the participants' altitude spread plus a sensible floor is wider than
13.1's 100 ft step, so a run that never climbed could still sit inside the
envelope. Each case asserts its own response with bounds taken from what the
participants themselves achieve — 13.2's band accepts 275–285.5 kt because
"reached 277 exactly" would fail two of the three published solutions, and
13.4 is judged at t = 60 s, past which the flat-earth deviation formula
itself drifts (``sim_05`` reads 1817 ft at 239.9 s). The hold quantities are
asserted too: an altitude case must hold heading and KEAS.

.. code-block:: console

   $ python verify_trajectory.py --truth results/f16_truth.csv --case 13.1 \
       --reference <aetherion>/data/Atmos_13p1_SubsonicAltitudeChangeF16/Atmos_13p1_sim_02.csv \
       --reference <aetherion>/data/Atmos_13p1_SubsonicAltitudeChangeF16/Atmos_13p1_sim_04.csv \
       --reference <aetherion>/data/Atmos_13p1_SubsonicAltitudeChangeF16/Atmos_13p1_sim_05.csv
