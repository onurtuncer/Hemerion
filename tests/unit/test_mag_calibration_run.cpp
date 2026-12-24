// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------
// test_example_environment.cpp
// test_mag_calibration_run.cpp
//
// The calibration the co-simulation hosts fly before a flight with
// --mag-calibrate (examples/common/mag_calibration.hpp): it removes the drawn
// hard and soft iron given enough tilt, is worse with less, and says so when
// the attitudes do not define the correction. The fit itself is tested in
// modules/sensors (test_magnetic_calibration.cpp).
// ------------------------------------------------------------------------------
#include "mag_calibration.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace
{

int& failures()
{
  static int count = 0;
  return count;
}

void check(bool ok, const char* what)
{
  if (!ok)
  {
    std::cerr << "FAIL: " << what << "\n";
    ++failures();
  }
}

}  // namespace

int main()
{
  using hemerion::examples::calibrate_magnetometer;
  using hemerion::examples::MagCalibrationRun;
  hemerion::sensors::mag::WmmField field;
  field.north_nt = 22000.0;
  field.east_nt = -4300.0;
  field.down_nt = 43000.0;
  hemerion::sensors::mag::mmc5983ma::fmu::Mmc5983maMeasurementConfig config;
  config.soft_iron_sigma = 0.02F;

  for (std::uint64_t seed = 1; seed <= 20; ++seed)
  {
    const MagCalibrationRun wide = calibrate_magnetometer(config, seed, field, 45.0);
    const MagCalibrationRun narrow = calibrate_magnetometer(config, seed, field, 15.0);
    check(wide.before_ut > 0.5, "the drawn iron is worth correcting");
    check(wide.after_ut < 0.25, "45 deg of tilt leave less than 0.25 uT in any attitude");
    check(narrow.after_ut > wide.after_ut, "15 deg leave more");
  }

  bool refused = false;
  try
  {
    (void)calibrate_magnetometer(config, 1, field, 3.0);
  }
  catch (const std::runtime_error&)
  {
    refused = true;
  }
  check(refused, "3 deg of tilt are refused, not fitted");

  std::cout << failures() << " failures\n";
  return failures() == 0 ? 0 : 1;
}
