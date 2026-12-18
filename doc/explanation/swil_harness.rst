.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _swil_harness:

The SWIL harness and the BSP bring-up
=====================================

This page explains what happens when ``tests/swil/test_led_blink.py`` runs, and
what the first run of ``apps/led_blink`` showed about the BSP. To build and run
the application yourself, follow :ref:`led_blink_tutorial`.

---

How the SWIL harness works
---------------------------

``tests/swil/conftest.py`` provides the ``renode_machine`` fixture:

1. Sets ``$repl`` to the absolute path of ``nucleo_h743zi2.repl`` via a
   ``Monitor`` command (``execute_script`` resolves relative paths against
   Renode's own install root, not the repo).
2. Runs ``sim/renode/scripts/swil_lockstep.resc``, which creates the Renode
   machine and loads the platform description.
3. Yields the ``Machine`` handle to the test function.
4. Calls ``Emulation().clear()`` on teardown.

``test_led_blinks`` then:

1. Loads the ELF via ``machine.load_elf()``.
2. Attaches a ``TerminalTester`` to the simulated USART3.
3. Calls ``Emulation().StartAll()`` to start the virtual CPU.
4. Asserts on ``tester.WaitFor("LED ON", ...)`` etc.

For details on the Renode platform description and the pyrenode3 API used,
see :ref:`swil_windows_setup` and the source files
``tests/swil/conftest.py``, ``tests/swil/test_led_blink.py``.

---

Relationship to the BSP
------------------------

``apps/led_blink`` is the first application that actually exercised
``bsp/stm32h743_nucleo`` at runtime. Two pre-existing bugs in the BSP were
discovered and fixed during its development:

- **MPU background region ``DisableExec``:** The ``MPU_Config()`` call in
  ``system_stm32h7xx.c`` had ``MPU_INSTRUCTION_ACCESS_DISABLE`` on the
  catch-all 4 GB region, making all code non-executable (instant MemManage
  Fault at reset). The correct value for the background region is
  ``MPU_INSTRUCTION_ACCESS_ENABLE``.

- **FreeRTOS indirect routing:** The GCC_ARM_CM7 port requires SVC/PendSV
  handlers to be installed either directly (function pointer = FreeRTOS symbol)
  or indirectly (wrapper that branches to the FreeRTOS symbol). Because
  ``.isr_vector`` lives in flash (read-only), the vector table cannot be
  patched at runtime — indirect routing via ``freertos_hooks.c`` is mandatory,
  and ``configCHECK_HANDLER_INSTALLATION`` must be set to ``0`` to suppress
  the port's own Direct-Routing startup assertion.

See :ref:`bsp_freertos_wiring` for a full explanation of both.
