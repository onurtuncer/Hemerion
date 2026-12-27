# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Unit tests for host-side code that does not belong to a module.
#
# examples/ cannot be tested where it lives: every example needs an Aetherion plant FMU, and the preset CI runs ctest
# under (test-native) builds no examples at all. So the examples' pure logic -- a formula out of MIL-F-8785C, an option
# parser, and the two GPS receiver presets the documentation quotes -- lives in a header with no FMI, no Ecos and no
# sockets, and is covered here instead. The co-simulation smoke tests stay in examples/, registered only where a plant
# FMU was found, so their absence in CI is visible in the test count rather than scored as a pass.
# ------------------------------------------------------------------------------

# Host-only. The cross (test-swil) build compiles with -fno-exceptions, and examples/common/environment.hpp reports a
# bad --wind or --atmosphere by throwing std::invalid_argument -- the option parser for a desktop co-simulation host,
# which is not code that will ever run on the STM32H743. Same gate, and the same reason, as apps/can_actuator_link.
if(CMAKE_CROSSCOMPILING)
  return()
endif()

add_executable(test_hemerion_example_environment test_example_environment.cpp)
target_include_directories(test_hemerion_example_environment PRIVATE "${CMAKE_SOURCE_DIR}/examples/common")
target_link_libraries(test_hemerion_example_environment PRIVATE hemerion_test_support)

# What the autopilot flies on when its feedback changes from the plant to the estimate.
add_executable(test_hemerion_blended_pose test_blended_pose.cpp)
target_include_directories(test_hemerion_blended_pose PRIVATE "${CMAKE_SOURCE_DIR}/examples/f16_autopilot_ecos")
target_link_libraries(test_hemerion_blended_pose PRIVATE hemerion_test_support)
add_test(NAME examples.blended_pose COMMAND test_hemerion_blended_pose)
set_tests_properties(examples.blended_pose PROPERTIES LABELS "unit")

# The magnetometer calibration before a flight (examples/common/mag_calibration.hpp).
add_executable(test_hemerion_mag_calibration_run test_mag_calibration_run.cpp)
target_include_directories(test_hemerion_mag_calibration_run PRIVATE "${CMAKE_SOURCE_DIR}/examples/common")
target_link_libraries(test_hemerion_mag_calibration_run PRIVATE hemerion_sensors hemerion_test_support)

# The hosts' pacing report and the Windows timer-resolution scope (examples/common/pacing.hpp).
add_executable(test_hemerion_pacing test_pacing.cpp)
target_include_directories(test_hemerion_pacing PRIVATE "${CMAKE_SOURCE_DIR}/examples/common")
target_link_libraries(test_hemerion_pacing PRIVATE hemerion_test_support)
if(WIN32)
  target_link_libraries(test_hemerion_pacing PRIVATE winmm)
endif()
add_test(NAME examples.mag_calibration COMMAND test_hemerion_mag_calibration_run)
set_tests_properties(examples.mag_calibration PROPERTIES LABELS "unit")

add_test(NAME examples.pacing COMMAND test_hemerion_pacing)
set_tests_properties(examples.pacing PROPERTIES LABELS "unit")

add_test(NAME examples.environment COMMAND test_hemerion_example_environment)
set_tests_properties(examples.environment PROPERTIES LABELS "unit")

# The log contract with Aetherion's replay (sensor fusion step 2): the names the examples write, against a pinned copy
# of the names Aetherion v0.18.0 binds. Pure, so it runs in CI like the test above.
add_executable(test_hemerion_log_contract test_log_contract.cpp)
target_include_directories(test_hemerion_log_contract PRIVATE "${CMAKE_SOURCE_DIR}/examples/common")
target_link_libraries(test_hemerion_log_contract PRIVATE hemerion_test_support)

add_test(NAME examples.log_contract COMMAND test_hemerion_log_contract)
set_tests_properties(examples.log_contract PROPERTIES LABELS "unit")

# The pinned copy against the real thing, where an Aetherion install is around to read it from. Registered only then, so
# its absence in CI shows in the test count rather than scoring a skip as a pass.
find_file(
  HEMERION_AETHERION_LOG_CONTRACT
  NAMES Aetherion/Estimation/LogContract.h
  HINTS "${AETHERION_ROOT}" "$ENV{AETHERION_ROOT}"
  PATHS "$ENV{ProgramFiles}/Aetherion" "/usr/local" "/opt/aetherion"
  PATH_SUFFIXES include)
find_package(Python3 COMPONENTS Interpreter QUIET)
if(HEMERION_AETHERION_LOG_CONTRACT AND Python3_Interpreter_FOUND)
  add_test(NAME examples.log_contract_upstream
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/scripts/check_log_contract.py" --aetherion-header
                   "${HEMERION_AETHERION_LOG_CONTRACT}")
  set_tests_properties(examples.log_contract_upstream PROPERTIES LABELS "unit")
else()
  message(STATUS "Aetherion LogContract.h not found (set AETHERION_ROOT) -- examples.log_contract_upstream not added")
endif()

# The step-7 table's reader (scripts/aggregate_replay_summaries.py) against summaries shaped like the pinned
# EKFReplay's, and the 3D-fix threshold scripts/run_integration_case.py derives from the run length. Needs Python only.
if(Python3_Interpreter_FOUND)
  add_test(NAME scripts.aggregate_replay_summaries
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_aggregate_replay_summaries.py")
  set_tests_properties(scripts.aggregate_replay_summaries PROPERTIES LABELS "unit")
  # The arrival-clock fit (scripts/fit_arrival_clock.py) against synthetic logs with a known clock.
  add_test(NAME scripts.fit_arrival_clock COMMAND "${Python3_EXECUTABLE}"
                                                  "${CMAKE_CURRENT_SOURCE_DIR}/test_fit_arrival_clock.py")
  set_tests_properties(scripts.fit_arrival_clock PROPERTIES LABELS "unit")
  # The Aetherion interface lock (scripts/check_aetherion_interfaces.py): it holds here, and each break is caught.
  add_test(NAME scripts.check_aetherion_interfaces
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_check_aetherion_interfaces.py")
  set_tests_properties(scripts.check_aetherion_interfaces PROPERTIES LABELS "unit")
  # The GNC FMU's port check (scripts/check_px4_measurement_ports.py): a complete description passes, each break is
  # caught. The packaged FMU itself is checked in the fmu-native build, by modules/gnc/fmu.
  add_test(NAME scripts.check_px4_measurement_ports
           COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_check_px4_measurement_ports.py")
  set_tests_properties(scripts.check_px4_measurement_ports PROPERTIES LABELS "unit")
  # The GNC FMU's reference page (scripts/check_gnc_fmu_reference.py), likewise.
  add_test(NAME scripts.check_gnc_fmu_reference COMMAND "${Python3_EXECUTABLE}"
                                                        "${CMAKE_CURRENT_SOURCE_DIR}/test_check_gnc_fmu_reference.py")
  set_tests_properties(scripts.check_gnc_fmu_reference PROPERTIES LABELS "unit")
  # Two runs' value columns compared exactly (scripts/compare_run_values.py): the check that a timing change moved no
  # sensor value.
  add_test(NAME scripts.compare_run_values COMMAND "${Python3_EXECUTABLE}"
                                                   "${CMAKE_CURRENT_SOURCE_DIR}/test_compare_run_values.py")
  set_tests_properties(scripts.compare_run_values PROPERTIES LABELS "unit")
  # The navigation verdict per check-case (scripts/judge_navigation.py) against reports built to fail one criterion at a
  # time.
  add_test(NAME scripts.judge_navigation COMMAND "${Python3_EXECUTABLE}"
                                                 "${CMAKE_CURRENT_SOURCE_DIR}/test_judge_navigation.py")
  set_tests_properties(scripts.judge_navigation PROPERTIES LABELS "unit")
  # The gnc.fmu Monte Carlo table (scripts/aggregate_navigation_batch.py) against synthetic runs of known consistency.
  # It needs numpy, which the build jobs do not install, so it is added only where the interpreter has it.
  execute_process(COMMAND "${Python3_EXECUTABLE}" -c "import numpy" RESULT_VARIABLE hemerion_python_numpy OUTPUT_QUIET
                                                                                                          ERROR_QUIET)
  if(hemerion_python_numpy EQUAL 0)
    add_test(NAME scripts.aggregate_navigation_batch
             COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_aggregate_navigation_batch.py")
    set_tests_properties(scripts.aggregate_navigation_batch PROPERTIES LABELS "unit")
  else()
    message(STATUS "Python has no numpy -- scripts.aggregate_navigation_batch not added")
  endif()
endif()
