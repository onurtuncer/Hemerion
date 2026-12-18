.. ------------------------------------------------------------------------------
.. Project: Aetherion
.. Copyright (c) 2025, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. Documentation master file
   It should at least
   contain the root `toctree` directive.

.. _mainpage:

.. Flight Dynamics with Spatial Vector Algebra documentation master file

Flight Dynamics with Spatial Vector Algebra
===========================================

.. raw:: html

   <p><strong>Author:</strong> Onur Tuncer, PhD<br>
   Istanbul Technical University, Dept. of Aeronautical Engineering<br>
   Maslak, Istanbul, Türkiye<br>
   <a href="mailto:onur.tuncer@itu.edu.tr">onur.tuncer@itu.edu.tr</a><br>
   <strong>Version:</strong> 0.8.7 (May 13th, 2026)</p>

How this documentation is organised
-----------------------------------

The pages follow the `Diátaxis <https://diataxis.fr>`_ framework, which sorts
documentation by what the reader needs at that moment:

.. list-table::
   :header-rows: 1
   :widths: 18 32 50

   * - Section
     - You are
     - It gives you
   * - :ref:`tutorials`
     - learning
     - a guided lesson that ends with something working
   * - :ref:`how-to`
     - doing a task
     - steps to a specific goal
   * - :ref:`reference`
     - looking something up
     - dry, complete, structured facts
   * - :ref:`explanation`
     - trying to understand
     - background, design reasoning and results

A page belongs to one section only. When a page starts to serve two needs, it is
split and the halves link to each other.

.. toctree::
   :maxdepth: 2

   tutorials/index
   how-to/index
   reference/index
   explanation/index

Indices
=======

* :ref:`genindex`
* :ref:`search`
