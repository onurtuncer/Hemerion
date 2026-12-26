# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
# apps/gnc_timing -- execution time and stack of the navigation filter on the STM32H743 (TODO-sensor-fusion.md, step
# 11). Flash it to a NUCLEO-H743ZI2 for cycles, or run it with scripts/run_gnc_timing.py for instruction counts.
# ------------------------------------------------------------------------------

if(TARGET hemerion_bsp_stm32h743_nucleo)
  set(HEMERION_GNC_TIMING_HISTORY 64 CACHE STRING "IMU snapshots the gnc_timing app keeps; 64 are 0.25 s at 250 Hz")

  add_executable(gnc_timing main.cpp)

  target_link_libraries(gnc_timing PRIVATE hemerion_bsp_stm32h743_nucleo hemerion_gnc)
  target_compile_features(gnc_timing PRIVATE cxx_std_23)
  target_compile_definitions(gnc_timing PRIVATE HEMERION_GNC_TIMING_HISTORY=${HEMERION_GNC_TIMING_HISTORY})

  if(CMAKE_OBJCOPY)
    add_custom_command(
      TARGET gnc_timing
      POST_BUILD
      COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:gnc_timing> $<TARGET_FILE_DIR:gnc_timing>/gnc_timing.hex
      COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:gnc_timing> $<TARGET_FILE_DIR:gnc_timing>/gnc_timing.bin
      COMMENT "Generating gnc_timing.hex / gnc_timing.bin")
  endif()
endif()
