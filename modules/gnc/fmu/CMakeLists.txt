# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
# hemerion_gnc_fmu -- the flight computer's navigation side as an FMI Co-Simulation FMU (sensor fusion step 10): the bus
# master for the IMU (shared-memory SPI), BMP390 (shared-memory I2C) and GPS (UDP) sensor FMUs, running the on-target
# drivers and hemerion::gnc::NavigationFilter, with the estimate on FMI outputs. See fmu_main.cpp.
#
# Native-only, added by modules/gnc/CMakeLists.txt when HEMERION_BUILD_FMU is ON. Packaged as
# ${HEMERION_FMU_OUTPUT_DIR}/fmi2/hemerion_gnc_fmu.fmu (and fmi3/), which examples/f16_trim_ecos loads with --gnc.
# ------------------------------------------------------------------------------

if(WIN32)
  set(_hemerion_gnc_fmu_socket ws2_32)
else()
  set(_hemerion_gnc_fmu_socket "")
endif()

generateFMU(
  hemerion_gnc_fmu
  FMI_VERSIONS fmi2 fmi3
  SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/fmu_main.cpp"
  LINK_TARGETS
    hemerion_gnc
    hemerion_sensors
    hemerion_spi_shm
    hemerion_i2c_shm
    hemerion_udp_bridge
    ${_hemerion_gnc_fmu_socket}
  DESTINATION "${HEMERION_FMU_OUTPUT_DIR}")

unset(_hemerion_gnc_fmu_socket)

# The decoded-sample outputs (ADR-0001): the packaged ports against the PX4 measurement contract, and the published
# samples against the truth given to the sensor FMUs. The second loads the FMUs with FMPy and is added only where the
# interpreter has it; CI installs it.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  add_test(NAME fmu.hemerion_gnc_fmu.px4_ports
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/scripts/check_px4_measurement_ports.py"
                   "${HEMERION_FMU_OUTPUT_DIR}/fmi2/hemerion_gnc_fmu.fmu")
  set_tests_properties(fmu.hemerion_gnc_fmu.px4_ports PROPERTIES LABELS "fmu")
  # doc/reference/gnc_fmu.rst against the variables of the packaged FMU.
  add_test(NAME fmu.hemerion_gnc_fmu.reference
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/scripts/check_gnc_fmu_reference.py"
                   "${HEMERION_FMU_OUTPUT_DIR}/fmi2/hemerion_gnc_fmu.fmu")
  set_tests_properties(fmu.hemerion_gnc_fmu.reference PROPERTIES LABELS "fmu")
  execute_process(COMMAND "${Python3_EXECUTABLE}" -c "import fmpy" RESULT_VARIABLE hemerion_python_fmpy OUTPUT_QUIET
                                                                                                        ERROR_QUIET)
  if(hemerion_python_fmpy EQUAL 0)
    add_test(NAME fmu.hemerion_gnc_fmu.decoded_samples
             COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tests/fmu/test_px4_measurement_outputs.py"
                     "${HEMERION_FMU_OUTPUT_DIR}/fmi2")
    set_tests_properties(
      fmu.hemerion_gnc_fmu.decoded_samples
      PROPERTIES LABELS
                 "fmu"
                 TIMEOUT
                 300)
    # The PX4 bridge profile of examples/f16_px4 against the packaged FMUs.
    add_test(NAME fmu.px4_bridge_profile
             COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tests/fmu/test_px4_bridge_profile.py"
                     "${HEMERION_FMU_OUTPUT_DIR}/fmi2")
    set_tests_properties(fmu.px4_bridge_profile PROPERTIES LABELS "fmu")
  else()
    message(STATUS "Python has no fmpy -- fmu.hemerion_gnc_fmu.decoded_samples and fmu.px4_bridge_profile not added")
  endif()
endif()
