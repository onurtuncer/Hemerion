# ------------------------------------------------------------------------------
# Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
#
# SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
# ------------------------------------------------------------------------------
# The Aetherion interface versions this Hemerion implements (ADR-0001, "Version lock").
#
# Three values lock the PX4 measurement contract: its version, the SHA-256 of the file that defines it, and the first
# Aetherion release that ships it. interfaces/ holds a verbatim copy of that file, so that Hemerion's own tests need no
# Aetherion install. scripts/check_aetherion_interfaces.py checks the copy against the SHA-256 here and, given an
# install, checks the install too.
#
# This is separate from the plant pin in aetherion_plant_version.cmake: that one says which build the baseline figures
# come from, this one says what the FMU ports mean. To move to a new contract version, change all three lines together
# and replace the copy.
# ------------------------------------------------------------------------------

# Read by scripts/check_aetherion_interfaces.py as well, so keep each on one line in this form.
set(HEMERION_PX4_MEASUREMENT_VERSION 1)
set(HEMERION_PX4_MEASUREMENT_SHA256 ed59fb1aa278c29d2ca7a0affa4f356c237e4421c1b40b75de2a9e39fc25d5d3)
set(HEMERION_PX4_MEASUREMENT_SINCE_AETHERION 0.22.0)

# Fails configure if the Aetherion install at <prefix> does not ship the pinned measurement contract, byte for byte.
function(hemerion_require_px4_measurement_contract prefix)
  set(_name px4_measurement_v${HEMERION_PX4_MEASUREMENT_VERSION}.json)
  set(_file "${prefix}/share/Aetherion/interfaces/${_name}")
  if(NOT EXISTS "${_file}")
    message(FATAL_ERROR "The Aetherion install at ${prefix} does not ship ${_name}. Install Aetherion >= "
                        "${HEMERION_PX4_MEASUREMENT_SINCE_AETHERION}.")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_file}")
  file(SHA256 "${_file}" _sha256)
  if(NOT
     _sha256
     STREQUAL
     HEMERION_PX4_MEASUREMENT_SHA256)
    message(FATAL_ERROR "${_file} is not the measurement contract this Hemerion implements: SHA-256 ${_sha256}, "
                        "pinned ${HEMERION_PX4_MEASUREMENT_SHA256}. See cmake/aetherion_interfaces.cmake.")
  endif()
  message(STATUS "PX4 measurement contract ${HEMERION_PX4_MEASUREMENT_VERSION} matches the Aetherion install")
endfunction()
