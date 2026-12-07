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
