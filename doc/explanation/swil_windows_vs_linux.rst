.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _swil_windows_vs_linux:

Why the Windows SWIL flow differs from the Linux one
====================================================

The CI pipeline runs the SWIL tests in one Linux environment; a Windows machine
cannot. This page explains the difference. For the setup steps, follow
:ref:`swil_windows_setup`.

The ``test-swil`` CMake preset is designed for a single Linux environment
that has both the ARM GNU Toolchain and a CoreCLR Renode build — matching
the CI pipeline (Ubuntu 24.04 + Renode container). It configures,
cross-compiles, and runs tests in one step:

.. code-block:: bash

    # This is the CI flow (Linux only):
    cmake --preset test-swil
    cmake --build --preset test-swil
    ctest --preset test-swil -L swil

Note that even on Linux this is now two builds, not one: the cross ``test-swil``
build for the firmware, plus a native ``test-native`` build for
``test_baro_logger.py``'s host tools. The CI job runs both.

On a Windows dev machine the pipeline is intentionally split:
``cmake --preset renode-h743`` on Windows for the cross-compile (ARM toolchain
there), pytest on WSL for the Renode test harness (CoreCLR Renode there). The
``find_package(Renode)`` / ``find_package(Pyrenode3)`` gate in
``tests/swil/CMakeLists.txt`` detects this automatically — when configured on
Windows it silently skips the ``swil.led_blink`` and ``swil.baro_logger`` CTest
entries rather than failing, since Windows Renode can't serve pyrenode3.

.. warning::

   A skipped pytest is a **passed** ctest. Both SWIL tests once skipped
   silently in CI — ``conftest.firmware_elf()`` looked under
   ``build/renode-h743/`` while the job builds ``test-swil`` into
   ``build/test-swil/`` — so the suite reported success having run nothing.
   CI now sets ``HEMERION_SWIL_STRICT=1``, which turns every "not built" skip
   into a failure naming the missing build step. Set it locally too whenever
   you mean "these tests must actually run".
