# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
# Native tests for modules/gnc: replay equivalence against Aetherion's golden vectors, the contract between the two
# repositories. Only added when HEMERION_BUILD_TESTS is ON (test-native preset).
# ------------------------------------------------------------------------------

add_executable(test_hemerion_gnc_replay test_replay_equivalence.cpp)
target_link_libraries(test_hemerion_gnc_replay PRIVATE hemerion_gnc hemerion_test_support)
target_compile_definitions(test_hemerion_gnc_replay PRIVATE HEMERION_GNC_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
                                                            HEMERION_GNC_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../src")

add_test(NAME gnc.replay_equivalence COMMAND test_hemerion_gnc_replay)
set_tests_properties(gnc.replay_equivalence PROPERTIES LABELS "unit")

# Step 10: the measurement preprocessing against Aetherion's values, and the delayed-measurement handling.
add_executable(test_hemerion_gnc_conversions test_gnc_conversions.cpp)
target_link_libraries(test_hemerion_gnc_conversions PRIVATE hemerion_gnc)
add_test(NAME gnc.conversions COMMAND test_hemerion_gnc_conversions)
set_tests_properties(gnc.conversions PROPERTIES LABELS "unit")

add_executable(test_hemerion_gnc_navigation test_navigation_filter.cpp)
target_link_libraries(test_hemerion_gnc_navigation PRIVATE hemerion_gnc hemerion_fault)
add_test(NAME gnc.navigation_filter COMMAND test_hemerion_gnc_navigation)
set_tests_properties(gnc.navigation_filter PROPERTIES LABELS "unit")

# The contract's other half: a golden file whose hash differs from the compiled-in one is refused, not replayed. The
# copy is made at configure time with the last hex digit changed; the test passes only if the binary says it refused.
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/data/nav-baro-gnss-mag19_left-invariant_reset_relinearised.txt" _golden)
string(
  REGEX
  REPLACE "\nhash,0x([0-9a-f]+)[0-9a-f]\n"
          "\nhash,0x\\1f\n"
          _golden_wrong_hash
          "${_golden}")
if(_golden_wrong_hash STREQUAL _golden)
  string(
    REGEX
    REPLACE "\nhash,0x([0-9a-f]+)f\n"
            "\nhash,0x\\10\n"
            _golden_wrong_hash
            "${_golden}")
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/golden_wrong_hash.txt" "${_golden_wrong_hash}")
add_test(NAME gnc.replay_refuses_wrong_hash COMMAND test_hemerion_gnc_replay
                                                    "${CMAKE_CURRENT_BINARY_DIR}/golden_wrong_hash.txt")
set_tests_properties(
  gnc.replay_refuses_wrong_hash
  PROPERTIES LABELS
             "unit"
             PASS_REGULAR_EXPRESSION
             "REFUSED: golden hash")
