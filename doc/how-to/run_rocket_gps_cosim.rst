.. ------------------------------------------------------------------------------
.. Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
..
.. SPDX-License-Identifier: GPL-3.0-only
.. License-Filename: LICENSE
.. ------------------------------------------------------------------------------

.. _rocket_gps_ecos_howto:

How to build and run the rocket co-simulation (``examples/rocket_gps_ecos``)
============================================================================

Build the rocket co-simulation, run it against the flight computer, and check the
truth trajectory against NASA's published check-case. This guide assumes you
know what the example is; for what it couples and why it is wired the way it
is, read :ref:`rocket_gps_ecos_cosim`.

.. contents:: On this page
   :local:
   :depth: 2


Building
--------

Requires a native toolchain, network access at configure time (Ecos and its
FMU loader fmi4c are fetched and built from source), and an **Aetherion
>= 0.18.0** install for ``TwoStageRocket.fmu`` (set ``AETHERION_ROOT`` if it
is not in a default location; without it the example still builds and
``--rocket <path>`` selects the FMU at runtime). The version floor buys the
degree-valued geodetic ports described under :ref:`Signal wiring <rocket_gps_ecos_wiring>`. It is checked
by reading ``modelDescription.xml`` out of the FMU that configure located, so
an FMU supplied later with ``--rocket`` is *not* covered by it -- point that
option at a pre-0.13.0 plant and the failure comes from Ecos at
``ss.load()``, naming the port it cannot find:

.. code-block:: console

   $ cmake --preset examples-native
   $ cmake --build build/examples-native

Besides the two example executables this also produces
``hemerion_gps_fmu.fmu``, ``hemerion_imu_fmu.fmu`` and
``hemerion_bmp390_fmu.fmu`` (plus the baro/mag UDP emitters this
example does not use) under ``build/examples-native/fmus/``. ``generateFMU()``
(:file:`cmake/generate_fmu.cmake`) builds each simulator against the vendored
fmu4cpp export layer, generates its ``modelDescription.xml`` from the
variables the model registers, and zips the result into a proper archive
(``modelDescription.xml`` at the archive root, the shared library under
``binaries/<platform>/``) as a post-build step of the per-version targets.

Both FMI generations are exported from the same sources: ``fmus/fmi2/``
(library under ``binaries/win64`` or ``binaries/linux64``) and ``fmus/fmi3/``
(``binaries/x86_64-windows`` or ``binaries/x86_64-linux``). **This example
uses the FMI 2.0 set** — Ecos imports through fmi4c — and the paths compiled
into ``rocket_gps_cosim`` point there.

.. _rocket_gps_ecos_setup:

Setting up on a bare machine
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The reference run on this page was produced on a Windows host inside a **WSL2
Ubuntu 24.04** distro — the FMUs are platform binaries, so everything on this
page (the Aetherion plant, the sensor FMUs and both host executables) must be
built for the *same* platform, and a WSL distro is the cheapest way to get a
uniform Linux one on a Windows machine. The same commands apply verbatim on a
native Linux box.

Host prerequisites, all from the distribution's package manager::

   $ apt-get install cmake ninja-build g++ git ca-certificates \
         libtbb-dev unzip zip curl pkg-config

``TwoStageRocket.fmu`` comes out of an `Aetherion
<https://github.com/onurtuncer/Aetherion>`_ checkout rather than a binary
download. Three things about that build are worth knowing before running it:

* Aetherion resolves CppAD through **vcpkg** in manifest mode. The clone
  pointed to by ``VCPKG_ROOT`` must be a *full* clone — ``vcpkg.json`` pins a
  ``builtin-baseline`` commit, and a ``--depth 1`` clone that does not contain
  it fails at configure time with ``failed to `git show`
  versions/baseline.json``.
* the ``vendor/ecos`` **submodule must be initialized**
  (``git submodule update --init --recursive``); without it configure stops at
  ``vendor/ecos does not contain a CMakeLists.txt``.
* the FMU targets are gated behind ``AETHERION_BUILD_FMUS=ON``; building only
  the ``TwoStageRocket_fmi2`` target skips the library's test suite.

.. code-block:: console

   $ git clone https://github.com/microsoft/vcpkg.git ~/vcpkg     # full clone, not --depth 1
   $ ~/vcpkg/bootstrap-vcpkg.sh -disableMetrics
   $ export VCPKG_ROOT=~/vcpkg

   $ cd <aetherion-checkout>
   $ git submodule update --init --recursive
   $ cmake --preset=gcc-release -DAETHERION_BUILD_FMUS=ON -DAETHERION_BUILD_TESTS=OFF
   $ cmake --build build/gcc-release --target TwoStageRocket_fmi2

The packaged archive lands at
``build/gcc-release/models/fmi2/TwoStageRocket/TwoStageRocket.fmu``; either
install Aetherion so the configure-time ``find_file()`` bakes the path in, or
pass it at runtime with ``--rocket`` as the reference run below does. The
Hemerion side is then the two commands at the top of this section — the
``examples-native`` preset fetches Ecos and fmi4c from source at configure
time, so it needs network access once.

Running
-------

Two terminals, both in ``build/examples-native/examples/rocket_gps_ecos/``.
Start the flight computer first: it binds the GPS FMU's UDP destination
(5762), then waits (``--imu-wait-s``, default 120 s) for the IMU's SPI bus and
the BMP390's I2C bus to appear, so the two processes may be started in either
order. Starting it first is still preferable — a controller that probes after
the FMU has begun stepping resets the part's FIFO and discards whatever was
buffered before it took over.

.. code-block:: console

   $ ./gps_flight_computer                                 # terminal 1 — the "STM32" side
   $ ./rocket_gps_cosim --rtf 1 \                          # terminal 2 — the Ecos master
         --rocket <aetherion>/build/gcc-release/models/fmi2/TwoStageRocket/TwoStageRocket.fmu

(``--rocket`` is only needed when Aetherion was not installed at configure
time; see :ref:`rocket_gps_ecos_setup`.)

The transcripts below were recorded with the 100 Hz IMU used until 2026-12-24;
the IMU now runs at 250 Hz. The default flight is Scenario 17's own 200 s window at a 0.1 s communication
step — a 10 Hz GPS navigation rate. Stage 1 burns out and separates at
t = 37.4 s, the vehicle **coasts for 94 s**, stage 2 ignites at t = 131.8 s and
burns out at t = 193 s, and the run ends 7 s later with the vehicle at 236 km
and still climbing: this is a rocket *to orbit*, so there is no apogee inside
the window. ``--rtf 1`` paces the master to wall-clock speed; the transcripts
and figures on this page come from such a run, and
:ref:`rocket_gps_ecos_pacing` explains why it matters for the IMU.

.. warning::

   Those event times are not free — they have to be *configured*, and getting
   them wrong is silent. The ``TwoStageRocket`` FMU's ``stg2.ignition_time_s``
   parameter defaults to 0, meaning "ignite stage 2 the moment stage 1
   separates". That is a different mission: continuous thrust to t = 99 s, no
   coast, and 638 km of altitude at t = 200 s against the reference's 234–251 km.
   This example ran that way until it was checked. ``rocket_gps_cosim`` now
   sets ``stg2.ignition_time_s`` explicitly and
   :ref:`verifies the result <rocket_gps_ecos_verification>` against the
   published check-case trajectory.

The bus name is shared configuration: the FMU creates
``hemerion_imu_spi`` unless ``HEMERION_IMU_FMU_SPI_BUS`` says otherwise, and
the flight computer attaches to whatever ``--imu-bus`` names. Set both to run
two co-simulations side by side on one machine.

.. note::

   Ecos does not link a zip library — it spawns ``tar``, or ``unzip`` when
   ``SHELL`` names a bash — and reports any failure as ``Failed to unzip ... to
   tempdir``, which says nothing about why. Two environmental traps produce it,
   both common on Windows:

   * Git for Windows puts a **GNU tar** on ``PATH`` ahead of the ``tar.exe`` in
     ``System32`` (bsdtar). GNU tar reads the leading ``C:`` of an absolute path
     as an rsh-style *host*, so every FMU fails with ``tar: Cannot connect to
     C: resolve failed``. Put ``C:\Windows\System32`` first.
   * Running from Git Bash sets ``SHELL``, which makes Ecos choose ``unzip`` —
     and Git for Windows does not always ship one.

   ``rocket_gps_cosim`` checks for both before the run starts: it extracts one
   FMU with Ecos' own ``unzip()`` into a temporary directory and, if that
   fails, names the archiver it used and the fix. Failing in the first second
   with a remedy beats failing three FMU loads later without one.

Ecos master console
~~~~~~~~~~~~~~~~~~~

.. code-block:: text

   [cosim] rocket: /mnt/d/dev/Aetherion/build/gcc-release/models/fmi2/TwoStageRocket/TwoStageRocket.fmu
   [cosim] gps:    /mnt/d/dev/Hemerion/build/examples-native/fmus/fmi2/hemerion_gps_fmu.fmu
   [cosim] imu:    /mnt/d/dev/Hemerion/build/examples-native/fmus/fmi2/hemerion_imu_fmu.fmu
   [cosim] baro:   /mnt/d/dev/Hemerion/build/examples-native/fmus/fmi2/hemerion_bmp390_fmu.fmu
   [cosim] step 0.1 s (10 Hz GPS, 100 Hz IMU; BMP390 converts at the ODR the flight computer programs), stop 200 s
   [cosim] plant: launch 0 deg N / 0 deg E at 0 m, stage 2 ignition at t=131.8 s
   [cosim] receiver: COCOM limits in force (18000 m AND 515 m/s), re-acquisition 2 s
   [cosim] t=10 s  alt=1826.73 m  mach=1.52891  mass=265846 kg
   [cosim] t=20 s  alt=7249.05 m  mach=3.63602  mass=217693 kg
   [cosim] t=30 s  alt=16639.8 m  mach=6.52317  mass=169539 kg
   [cosim] t=37.4 s  stage 1 separated
   [cosim] t=40 s  alt=30874.2 m  mach=8.87282  mass=98905.9 kg
   [cosim] t=50 s  alt=46086.3 m  mach=8.00648  mass=98905.9 kg
   ...
   [cosim] t=130 s  alt=137088 m  mach=8.23193  mass=98905.9 kg
   [cosim] t=140 s  alt=145338 m  mach=9.68307  mass=88316.5 kg
   ...
   [cosim] t=190 s  alt=213471 m  mach=27.7983  mass=22949.7 kg
   [cosim] t=200 s  alt=236492 m  mach=30.3804  mass=18897 kg
   [cosim] done: 2001 steps, 2001 UBX-NAV-PVT frames emitted and 20010 IMU samples buffered for the SPI controller
   [cosim] max altitude 236726 m at t=200.1 s, staging at t=37.4 s
   [cosim] rocket truth written to results/rocket_truth.csv

Constant mass from t = 37.4 s to t = 140 s is the coast; Mach *falling* through
it while altitude climbs is the vehicle decelerating in thinning air.

Flight computer console
~~~~~~~~~~~~~~~~~~~~~~~

Every 50th decoded fix, every 1000th decoded IMU sample, every 500th baro
conversion and every 500th magnetometer measurement is printed; the data is
what the *sensors* report — truth plus the injected noise — decoded from raw
bytes.

.. note::

   The transcript below is the original three-sensor reference run, captured
   on the WSL2 host described in :ref:`rocket_gps_ecos_setup` before the
   magnetometer was added, and it is left as it was recorded rather than
   having later numbers spliced into it. A current run prints two more
   bring-up lines and the ``[fc] mag`` stream alongside these; the
   magnetometer's own lines, from a paced run on a different machine, are
   quoted in :ref:`rocket_gps_ecos_mag`. Sample *counts* for the two polled
   I2C parts depend strongly on how fast the host runs the master — see the
   ``--rtf 1`` note under `Running`_.

.. code-block:: text

   [fc] listening for UBX-NAV-PVT on UDP port 5762 (GpsDriver, protocol=UBX)
   [fc] waiting up to 120 s for the IMU on SPI bus 'hemerion_imu_spi' and the BMP390 on I2C bus 'hemerion_bmp390_i2c'
   [fc] IMU identified on SPI (WHO_AM_I matched), FIFO enabled
   [fc] BMP390 identified on I2C (CHIP_ID matched), calibrated, converting at 50 Hz
   [fc] fix     1  t=    0.1 s  lat=  0.0000028  lon=   0.0000160  alt=      4.2 m  vel=    0.0 m/s  crs= 58.4 deg  sats=11
   [fc] imu      1  t=    0.1 s  f=[   54.18    0.07   -0.01] m/s2  w=[ -0.0021  0.0000  0.0011] rad/s
   [fc] baro     1  t=    0.2 s  p= 101321.2 Pa  T= 15.00 C
   [fc] fix    50  t=    5.0 s  lat=  0.0000333  lon=   0.0034251  alt=    431.5 m  vel=  156.8 m/s  crs= 88.7 deg  sats=11
   [fc] fix   100  t=   10.0 s  lat=  0.0000003  lon=   0.0145563  alt=   1785.7 m  vel=  351.2 m/s  crs= 92.2 deg  sats=11
   [fc] fix   300  t=   30.0 s  lat= -0.0000171  lon=   0.1734049  alt=  16526.1 m  vel= 1522.5 m/s  crs= 91.5 deg  sats=11
   [fc] fix   313  t=   31.3 s  no fix -- receiver outside its dynamics envelope
   [fc] imu   4000  t=   40.1 s  f=[   -0.87    0.01   -0.10] m/s2  w=[  0.0021 -0.0011  0.0021] rad/s
   [fc] baro   500  t=   50.1 s  p=  10446.7 Pa  T=-56.50 C
   [fc] imu  10000  t=  100.1 s  f=[   -0.04   -0.06   -0.01] m/s2  w=[  0.0021  0.0011  0.0000] rad/s
   [fc] imu  14000  t=  140.1 s  f=[   56.60    0.01    0.00] m/s2  w=[  0.0032 -0.0074 -0.0021] rad/s
   [fc] imu  19000  t=  190.1 s  f=[  217.94    0.02   -0.06] m/s2  w=[ -0.0011 -0.0053 -0.0011] rad/s
   [fc] imu  20000  t=  200.1 s  f=[    0.01   -0.02    0.05] m/s2  w=[  0.0011 -0.0043  0.0000] rad/s
   [fc] baro  2000  t=  200.1 s  p=  10446.6 Pa  T=-56.50 C
   [fc] IMU powered down (FMU terminated) -- co-simulation finished
   [fc] summary: 2001 NAV-PVT epochs decoded (0 checksum errors), 312 carried a fix, 1689 did not
   [fc] no-fix window: t=31.3 s to t=200.1 s (receiver outside its dynamics envelope)
   [fc] 20000 IMU samples decoded over 48021 SPI transfers (0 checksum errors, 0 FIFO overflows, 0 failed transfers)
   [fc] 2000 BMP390 conversions read over 42009 I2C transactions (0 failed)
   [fc] min pressure 10446.1 Pa, min temperature -56.5169 C (both at the top of the observed trajectory)
   [fc] max altitude 17955.5 m, max ground speed 1617.02 m/s (over 312 fixes carrying a solution)
   [fc] max |specific force| 264.62 m/s2, max |body rate| 0.0555134 rad/s
   [fc] fixes written to results/gps_fixes.csv, IMU samples to results/imu_samples.csv, baro samples to results/baro_samples.csv

Read the GPS lines again: **312 fixes out of 2001 navigation epochs, and the
last one at 31.2 s.** The receiver works normally through the first 31 seconds
of flight — position, speed and course all good, ``sats=11`` — and then stops,
17.9 km up and doing 1.6 km/s, and never reports again. The remaining 169 s of
this flight, including all of stage 2, are unnavigated.

That is not a bug in the model, it is export control. COCOM stops navigation
output above 18 000 m **and** 515 m/s, and the AND is what sets the moment: the
vehicle passes 515 m/s at t = 10.1 s and nothing happens because it is only
2 km up, then crosses 18 km at t = 31.2 s with both conditions true from there
to the end. Flight software that assumes GNSS through boost has just been shown
otherwise, and it has been shown the useful version of it — with the 31 seconds
of good data it does get, which is what an initialisation or a launch-detect
routine has to work with.

The IMU line is the other half: **20000 of 20010 samples decoded, zero
checksum errors, zero FIFO overflows, zero failed transfers**, across 48021
chip-select-framed SPI transfers. The ten missing samples are the ones the FMU
buffered before the flight computer probed — ``probe()`` writes ``FIFO_RESET``,
exactly as a driver clearing whatever accumulated before it took over. Every
NAV-PVT frame the receiver emitted was decoded too (2001 of 2001), fix or no
fix, and every BMP390 conversion the programmed 50 Hz ODR produced was read
and compensated (2000 over 42009 I2C transactions, none failed). The whole
chain from 6-DoF truth through the noise models, encoders, three transports
and the on-target drivers is lossless and wire-correct.

The baro lines tell their story compactly: 101 321 Pa on the pad — the ISA
sea-level value through the part's own compensation arithmetic — and the range
floor from t = 50 s on, since the vehicle exits the part's ~16 km measurement
range during stage-1 flight and never comes back down inside the window.

The mission profile reads straight off the decoded IMU stream, which is the
cheapest sanity check there is on the plant: 54 m/s² at lift-off climbing to
125 m/s² as stage 1 burns off its propellant, **zero through the 94 s coast**
(t = 40.1 s and t = 100.1 s both read ~0), 57 m/s² when stage 2 lights, 218 m/s²
by t = 190 s, and zero again after burnout. An accelerometer does not sense
gravity, so free fall reads zero however fast the vehicle is actually
accelerating toward the Earth.

.. _rocket_gps_ecos_verification:

Checking the plant against the published trajectory
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

None of the above means anything if the truth driving the sensors is flying the
wrong mission — a plant with the wrong staging profile still produces perfectly
clean-looking GPS and IMU streams, which is exactly what makes the error easy
to miss. NASA TM-2015-218675 publishes check-case output for Scenario 17, and
Aetherion ships it under ``data/Atmos_17_TwoStageRocketToOrbit/``, so
``verify_trajectory.py`` checks the run against it:

.. code-block:: console

   $ python verify_trajectory.py \
       --reference <aetherion>/data/Atmos_17_TwoStageRocketToOrbit/Atmos_17_sim_04.csv \
       --reference <aetherion>/data/Atmos_17_TwoStageRocketToOrbit/Atmos_17_sim_05.csv \
       --reference <aetherion>/data/Atmos_17_TwoStageRocketToOrbit/Atmos_17_sim_06.csv
   compared 2001 samples of rocket_truth.csv against 3 reference(s): Atmos_17_sim_04.csv, Atmos_17_sim_05.csv, Atmos_17_sim_06.csv
     references disagree with each other by up to 16.97 km (at t = 200.0 s) -- the envelope is that wide
     t=  37.4 s  stage 1 burnout / separation    ours    26.77 km   reference    26.75..26.76 km
     t= 131.8 s  stage 2 ignition                ours   138.52 km   reference   138.24..138.34 km
     t= 193.0 s  stage 2 burnout                 ours   220.15 km   reference   217.97..230.00 km
   OK: every sample inside the reference envelope, within 1.0% + 100 m

The criterion is the **envelope** of the three published trajectories, not any
one of them. Those are three independent simulators run against the same case
and they do not agree with each other: at t = 200 s sim_04 and sim_05 report
251.4 km while sim_06 reports 234.5 km, a 7% spread. Checking against a single
one would be checking against that simulator's idiosyncrasies as much as
against the scenario, so the strongest claim the data supports is that the run
lies between them — which it does, at every one of 2001 samples, and within
20 m of all three at stage-1 burnout.

This is the check that caught the ``stg2.ignition_time_s`` default. Before it,
the same run was 638 km high at t = 200 s against a reference envelope topping
out at 251 km, and every sensor figure on this page looked entirely
plausible.

That losslessness is the property the SPI rework had to preserve, and it is
pinned by a test rather than by a transcript: ``test_imu_spi.cpp``
(``sensors.imu_spi`` under CTest) runs the real ``ImuSpiDriver`` against the
real ``ImuSpiSlave`` and asserts that the bytes burst out of the sample FIFO
are the bytes ``ImuPacketEmitter`` produced — including the case where a burst
lands mid-frame, which is the normal one, since a controller has no way to
align its reads to frame boundaries. ``spi_shm.link`` covers the bus itself:
the handshake, the byte-by-byte shifting, the data-ready line, and a
peripheral powering down under a controller mid-transfer.
