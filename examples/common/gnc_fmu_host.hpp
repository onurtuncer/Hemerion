// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file gnc_fmu_host.hpp
/// @brief What a co-simulation host does to fly the flight computer as an FMU
/// (`hemerion_gnc_fmu.fmu`, modules/gnc/fmu) -- shared by f16_trim_cosim and
/// f16_autopilot_cosim, so `--gnc` means the same in both.
///
///  - add_gnc_model(): the FMU, added last, and the plant's state connected to
///    its `init_*` inputs (the stand-in for alignment, step 11).
///  - set_gnc_parameters(): the LCI frame origin, the fix period and the gyro
///    full scale.
///  - NavLogger: the estimate as `nav_estimate.csv`, the file the separate
///    flight computer writes with --nav-config.
///  - write_gnc_summary(): the FMU's counters and NIS means on the console and
///    in `nav_summary.txt` beside the estimate.
///
/// The host must also step the models in the order they were added
/// (`fixed_step_algorithm(step, false)`), so the bus master reads each part
/// after the part has produced that step's samples. The magnetometer's bring-up
/// hold is on only if the FMU drives the part (set_gnc_magnetometer()).

#pragma once

#include "ecos/structure/simulation_structure.hpp"

#include "Hemerion/imu/imu_types.h"

#include "log_contract.hpp"
#include "mag_calibration.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hemerion::examples
{

/// @brief Adds the GNC FMU as `gnc` and connects the plant (`f16`) to its
/// initial-state inputs. Call after every other model: the FMU attaches to the
/// parts' buses in its own exit_initialisation_mode, after theirs created them.
///
/// The FMU latches these at its first step and never reads them again.
/// Heading comes from here, never from the GNSS course.
inline void add_gnc_model(ecos::simulation_structure& ss, const std::filesystem::path& gnc_fmu)
{
  // The string-URI overload, for the cross-drive reason the hosts give for every model.
  ss.add_model("gnc", gnc_fmu.string());
  for (const auto& [from, to] : { std::pair{ "f16::out.lat_deg", "gnc::init_lat_deg" },
                                  std::pair{ "f16::out.lon_deg", "gnc::init_lon_deg" },
                                  std::pair{ "f16::out.alt_m", "gnc::init_alt_m" },
                                  std::pair{ "f16::out.v_north_m_s", "gnc::init_v_north_m_s" },
                                  std::pair{ "f16::out.v_east_m_s", "gnc::init_v_east_m_s" },
                                  std::pair{ "f16::out.v_down_m_s", "gnc::init_v_down_m_s" },
                                  std::pair{ "f16::out.yaw_rad", "gnc::init_yaw_rad" },
                                  std::pair{ "f16::out.pitch_rad", "gnc::init_pitch_rad" },
                                  std::pair{ "f16::out.roll_rad", "gnc::init_roll_rad" } })
  {
    ss.make_connection<double>(from, to);
  }
}

/// The gyro full scale in deg/s, as the GNC FMU's imu_range_dps parameter takes it.
[[nodiscard]] inline int imu_range_dps(hemerion::sensors::imu::ImuRange range)
{
  switch (range)
  {
    case hemerion::sensors::imu::ImuRange::k250DpsPm16G:
      return 250;
    case hemerion::sensors::imu::ImuRange::k500DpsPm16G:
      return 500;
    case hemerion::sensors::imu::ImuRange::k2000DpsPm40G:
      break;
  }
  return 2000;
}

/// @brief The GNC FMU's parameters: the LCI frame origin the sidecar records
/// (at the same full precision), the GNSS fix period, the gyro full scale and
/// the budget for replaying late fixes.
inline void set_gnc_parameters(ecos::parameter_set& parameters,
                               double lat0_deg,
                               double lon0_deg,
                               double alt0_m,
                               double fix_period_s,
                               hemerion::sensors::imu::ImuRange imu_range,
                               int replay_intervals_per_step)
{
  parameters["gnc::replay_intervals_per_step"] = replay_intervals_per_step;
  parameters["gnc::lat0_deg"] = lat0_deg;
  parameters["gnc::lon0_deg"] = lon0_deg;
  parameters["gnc::alt0_m"] = alt0_m;
  parameters["gnc::fix_period_s"] = fix_period_s;
  parameters["gnc::imu_range_dps"] = imu_range_dps(imu_range);
}

/// @brief The magnetometer in the GNC FMU's filter: `sigma_ut` is the noise per
/// axis given to it, 0 leaves the part alone. `date_year` must be the date the
/// host evaluates the truth field at.
inline void set_gnc_magnetometer(ecos::parameter_set& parameters, double sigma_ut, double date_year)
{
  parameters["gnc::use_magnetometer"] = sigma_ut > 0.0 ? 1 : 0;
  if (sigma_ut > 0.0)
  {
    parameters["gnc::mag_sigma_ut"] = sigma_ut;
    parameters["gnc::mag_date_year"] = date_year;
  }
}

/// Initial sigma of the magnetometer bias after a calibration [uT]: several times what 30 deg of tilt leave, because an
/// installation also changes between the calibration and the flight.
inline constexpr double kCalibratedBiasSigma_ut = 0.3;

/// @brief Calibrates the magnetometer about to fly and gives the correction to
/// the GNC FMU. `tilt_deg` 0 flies uncalibrated. Call it once every mag:: parameter is set.
inline void calibrate_gnc_magnetometer(ecos::parameter_set& parameters,
                                       double tilt_deg,
                                       double hard_iron_ut,
                                       double soft_iron,
                                       int seed,
                                       const sensors::mag::WmmField& field)
{
  if (!(tilt_deg > 0.0))
  {
    return;
  }
  if (seed == 0)
  {
    throw std::invalid_argument("--mag-calibrate needs --seed: an unseeded magnetometer is another one in flight");
  }
  sensors::mag::mmc5983ma::fmu::Mmc5983maMeasurementConfig config;
  if (hard_iron_ut >= 0.0)
  {
    config.hard_iron_sigma_ut = static_cast<float>(hard_iron_ut);
  }
  config.soft_iron_sigma = static_cast<float>(soft_iron);
  const MagCalibrationRun run = calibrate_magnetometer(config, static_cast<std::uint64_t>(seed), field, tilt_deg);
  constexpr std::array<const char*, 3> kAxes = { "x", "y", "z" };
  for (std::size_t i = 0; i < 3; ++i)
  {
    parameters[(std::string("gnc::mag_cal_hard_iron_") + kAxes[i] + "_ut").c_str()] = run.correction.hard_iron_ut[i];
    for (std::size_t j = 0; j < 3; ++j)
    {
      parameters[(std::string("gnc::mag_cal_matrix_") + kAxes[i] + kAxes[j]).c_str()] =
          run.correction.soft_iron_inverse[i][j];
    }
  }
  // The filter's hard-iron state then starts at what a calibration leaves, not at an unknown installation's 2 uT.
  parameters["gnc::init_sigma_mag_bias_ut"] = kCalibratedBiasSigma_ut;
  std::cout << "[cosim] magnetometer calibrated from " << run.readings << " readings, tilt up to " << tilt_deg
            << " deg: largest field error " << run.before_ut << " uT before, " << run.after_ut
            << " uT after; the fit's own uncertainty " << run.correction.uncertainty_ut << " uT\n";
}

/// @brief The GNC FMU's estimate, written as nav_estimate.csv.
///
/// The FMU names its state and sigma outputs after the columns of
/// log_contract::kNavEstimateHeader, so this writes the same file the
/// separate flight computer writes with --nav-config, and
/// compare_navigation.py reads either. A row is written only when the
/// estimate's time moved: the estimate is per IMU sample, a step may carry
/// none.
class NavLogger
{
public:
  NavLogger(const std::filesystem::path& path, const ecos::simulation& sim)
  {
    if (path.has_parent_path())
    {
      std::filesystem::create_directories(path.parent_path());
    }
    out_.open(path);
    if (!out_)
    {
      throw std::runtime_error("cannot open " + path.string() + " for writing");
    }
    out_ << log_contract::kNavEstimateHeader << '\n' << std::setprecision(10);
    const std::string header(log_contract::kNavEstimateHeader);
    std::size_t begin = 0;
    while (begin <= header.size())
    {
      const std::size_t end = std::min(header.find(',', begin), header.size());
      const std::string column = header.substr(begin, end - begin);
      const std::string name = "gnc::" + (column == "t_s" ? std::string("nav_time_s") : column);
      auto* property = sim.get_real_property(name.c_str());
      if (property == nullptr)
      {
        throw std::runtime_error("the GNC FMU has no output " + name);
      }
      columns_.push_back(property);
      begin = end + 1;
    }
  }

  /// Appends the estimate if it moved since the last row.
  void write_row()
  {
    const double t = columns_.front()->get_value();
    if (!(t > last_time_s_))
    {
      return;
    }
    last_time_s_ = t;
    const char* separator = "";
    for (const auto* property : columns_)
    {
      out_ << separator << property->get_value();
      separator = ",";
    }
    out_ << '\n';
  }

private:
  std::ofstream out_;
  std::vector<ecos::property_t<double>*> columns_;
  double last_time_s_ = -std::numeric_limits<double>::infinity();
};

/// The GNC FMU's counters, for the console and, as key=value lines, in
/// nav_summary.txt beside the estimate: the FMU keeps no per-update log, so
/// this is where scripts/run_navigation_batch.py reads the NIS means from.
inline void write_gnc_summary(const ecos::simulation& sim, const std::filesystem::path& nav_csv)
{
  const auto count = [&sim](const std::string& name) { return sim.get_int_property(name.c_str())->get_value(); };
  const auto real = [&sim](const std::string& name) { return sim.get_real_property(name.c_str())->get_value(); };
  const std::filesystem::path summary_path = nav_csv.parent_path() / "nav_summary.txt";
  std::ofstream summary(summary_path);
  if (!summary)
  {
    throw std::runtime_error("cannot open " + summary_path.string() + " for writing");
  }
  summary << std::setprecision(10);
  for (const std::string name : { "imu_samples",
                                  "gnss_fixes",
                                  "baro_samples",
                                  "mag_samples",
                                  "updates_applied",
                                  "updates_rejected",
                                  "updates_too_old",
                                  "rewinds",
                                  "nav_valid" })
  {
    summary << name << '=' << count("gnc::" + name) << '\n';
  }
  for (const std::string name : { "nav_valid_since_s",
                                  "gnss_delay_max_s",
                                  "nis_mean_gnss_position",
                                  "nis_mean_gnss_velocity",
                                  "nis_mean_baro",
                                  "nis_mean_mag" })
  {
    summary << name << '=' << real("gnc::" + name) << '\n';
  }
  std::cout << "[cosim] gnc: " << count("gnc::imu_samples") << " IMU samples, " << count("gnc::gnss_fixes")
            << " 3D fixes, " << count("gnc::baro_samples") << " baro conversions; " << count("gnc::updates_applied")
            << " updates applied, " << count("gnc::updates_rejected") << " refused, " << count("gnc::updates_too_old")
            << " too old, " << count("gnc::rewinds") << " by rewind (latest by " << real("gnc::gnss_delay_max_s")
            << " s)\n"
            << "[cosim] gnc: estimate "
            << (count("gnc::nav_valid") != 0 ?
                    "valid from t = " + std::to_string(real("gnc::nav_valid_since_s")) + " s" :
                    std::string("NEVER VALID: GNSS has not aligned the filter, do not use its attitude"))
            << "\n"
            << "[cosim] gnc: mean NIS GNSS position " << real("gnc::nis_mean_gnss_position") << " (3), velocity "
            << real("gnc::nis_mean_gnss_velocity") << " (3), baro " << real("gnc::nis_mean_baro")
            << " (1), magnetometer " << real("gnc::nis_mean_mag") << " (3, " << count("gnc::mag_samples")
            << " readings)\n"
            << "[cosim] gnc: estimate written to " << nav_csv.string() << ", counters to " << summary_path.string()
            << "\n";
}

}  // namespace hemerion::examples
