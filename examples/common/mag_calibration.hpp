// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file mag_calibration.hpp
/// @brief A magnetic calibration before the flight, for the hosts that fly the
/// GNC FMU (`--mag-calibrate`).
///
/// The vehicle is turned through all headings at a set of pitch and roll angles
/// in the local field, with the magnetometer it will fly: the same error model,
/// built from the same seed as the MMC5983MA FMU's, so the same hard and soft
/// iron. The readings go through the on-target fit
/// (hemerion::sensors::mag::MagneticCalibration), and its correction is what
/// the GNC FMU applies before its filter. Nothing of the drawn errors reaches
/// the fit except through the readings; they are used only to report what the
/// correction leaves.
///
/// The model's soft iron is symmetric, which is the case the fit can recover in
/// full. A real installation can also turn the field by a constant angle, which
/// the fit cannot see (magnetic_calibration.h).

#pragma once

#include "Hemerion/mag/magnetic_calibration.h"
#include "Hemerion/mag/mmc5983ma/fmu/mmc5983ma_measurement_model.h"
#include "Hemerion/mag/mmc5983ma/mmc5983ma_registers.h"
#include "Hemerion/mag/world_magnetic_model.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace hemerion::examples
{

struct MagCalibrationRun
{
  sensors::mag::MagCorrection correction;
  std::size_t readings = 0;
  double before_ut = 0.0;  ///< largest field error over all attitudes, uncorrected
  double after_ut = 0.0;   ///< the same after the correction
};

/// @brief Calibrates the magnetometer that `config` and `seed` describe.
///
/// @param tilt_deg largest pitch and roll of the manoeuvre; the headings always go all the way round. Below
/// some 30 deg the fit still gives an answer, but a poor one (doc/explanation/gnc_navigation.rst).
/// @throws std::runtime_error if the readings do not define the correction: too little tilt.
[[nodiscard]] inline MagCalibrationRun
calibrate_magnetometer(const sensors::mag::mmc5983ma::fmu::Mmc5983maMeasurementConfig& config,
                       std::uint64_t seed,
                       const sensors::mag::WmmField& field,
                       double tilt_deg)
{
  namespace part = sensors::mag::mmc5983ma;
  // The true field in body axes, all headings times five pitch and five roll angles up to `tilt`.
  const auto manoeuvre = [&field](double tilt) {
    constexpr int kHeadings = 24;
    constexpr int kTilts = 2;  // each side of level
    const double step = tilt * std::numbers::pi / 180.0 / kTilts;
    std::vector<std::array<double, 3>> body;
    for (int heading = 0; heading < kHeadings; ++heading)
    {
      for (int pitch = -kTilts; pitch <= kTilts; ++pitch)
      {
        for (int roll = -kTilts; roll <= kTilts; ++roll)
        {
          body.push_back(
              sensors::mag::to_body(field, heading * 2.0 * std::numbers::pi / kHeadings, pitch * step, roll * step)
                  .to_microtesla());
        }
      }
    }
    return body;
  };
  const std::vector<std::array<double, 3>> truth = manoeuvre(tilt_deg);

  part::fmu::Mmc5983maMeasurementModel model(config, seed);
  // The part cancels its own bridge offset, as the driver's SET/RESET pair does in flight.
  part::Mmc5983maSensingState sensing;
  sensing.automatic_set_reset = true;
  const auto microtesla = [](std::uint32_t counts) {
    return (static_cast<double>(counts) - static_cast<double>(part::kMmc5983maNullFieldOutput)) /
           static_cast<double>(part::kMmc5983maLsbPerMicrotesla);
  };
  sensors::mag::MagneticCalibration calibration;
  for (const auto& b : truth)
  {
    const auto counts = model.measure(b[0], b[1], b[2], sensing);
    calibration.add_sample(microtesla(counts.x), microtesla(counts.y), microtesla(counts.z));
  }

  MagCalibrationRun run;
  run.readings = truth.size();
  if (calibration.solve(field.intensity_nt() * 1e-3, run.correction) != sensors::mag::MagCalibrationError::kNone)
  {
    throw std::runtime_error("the magnetic calibration did not converge: " + std::to_string(tilt_deg) +
                             " deg of tilt do not show enough of the field's directions");
  }

  // What is left in any attitude, not only those of the manoeuvre: against the drawn iron and without noise.
  for (const auto& b : manoeuvre(90.0))
  {
    std::array<double, 3> m{};
    for (std::size_t i = 0; i < 3; ++i)
    {
      m[i] = static_cast<double>(model.hard_iron_ut()[i]);
      for (std::size_t j = 0; j < 3; ++j)
      {
        m[i] += static_cast<double>(model.soft_iron()[i][j]) * b[j];
      }
    }
    const auto c = run.correction.apply(m[0], m[1], m[2]);
    run.before_ut = std::max(run.before_ut, std::hypot(m[0] - b[0], m[1] - b[1], m[2] - b[2]));
    run.after_ut = std::max(run.after_ut, std::hypot(c[0] - b[0], c[1] - b[1], c[2] - b[2]));
  }
  return run;
}

}  // namespace hemerion::examples
