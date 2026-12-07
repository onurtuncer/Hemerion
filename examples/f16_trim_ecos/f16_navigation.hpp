// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file f16_navigation.hpp
/// @brief The flight computer's navigation filter in the co-simulation loop (sensor fusion step 10).
///
/// What runs here is modules/gnc as the target will run it: hemerion::gnc::NavigationFilter, fed the samples the
/// on-target driver stacks decoded, on the time bases the flight computer actually has -- the IMU's payload stamps,
/// the GNSS fix's validity time (its epoch index), the barometer's SENSORTIME. A GNSS fix that arrives after the
/// filter has passed its validity time is applied by rewind and replay, so the receiver's latency costs nothing but
/// the replay.
///
/// What is harness, and has no counterpart on the target: reading the run's `.config` sidecar for the frame origin
/// and the initial state (a stand-in for the alignment step 11 brings; see log_contract.hpp), and the two CSV logs.
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include "hemerion/gnc/navigation_filter.h"

namespace hemerion::examples::f16_trim_ecos
{

/// Measurement noise the filter is told, where the receiver does not say: Aetherion's replay defaults, so a log
/// replayed there and the same samples run here are filtered alike.
struct NavigationNoise
{
  float baro_sigma_m = 1.0F;
  double gnss_horizontal_sigma_m = 1.5;  ///< when a fix carries no horizontal accuracy
  double gnss_vertical_sigma_m = 3.0;    ///< when a fix carries no vertical accuracy
  double gnss_speed_sigma_m_s = 0.1;     ///< when a fix carries no speed accuracy
};

class FlightNavigation
{
public:
  /// IMU snapshots kept: 2.55 s at 100 Hz, the longest GNSS delay (validity time to arrival) it can absorb.
  static constexpr std::size_t kHistory = 256;
  using Filter = hemerion::gnc::NavigationFilter<kHistory, 512, 64>;

  /// Reads the frame origin and the initial state from the sidecar, initialises the filter and opens both logs.
  /// False, with the reason in `error`, if any of that fails; the flight computer then runs without navigation.
  [[nodiscard]] bool start(const std::filesystem::path& run_config,
                           const std::filesystem::path& estimate_csv,
                           const std::filesystem::path& updates_csv,
                           const NavigationNoise& noise,
                           std::string& error);

  [[nodiscard]] bool running() const { return filter_ != nullptr; }

  /// One decoded IMU sample on the part's clock: propagate, then log the estimate.
  void imu(double part_time_s, const float* gyro_rad_s, const float* accel_m_s2);

  /// One NAV-PVT epoch with a 3D fix, valid at t (the fix's nominal time). Velocity only if the receiver sent it.
  struct Fix
  {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double altitude_m = 0.0;  ///< above the ellipsoid
    double horizontal_accuracy_m = 0.0;
    double vertical_accuracy_m = 0.0;
    bool velocity_valid = false;
    double vel_north_mps = 0.0;
    double vel_east_mps = 0.0;
    double vel_down_mps = 0.0;
    double speed_accuracy_mps = 0.0;
  };
  void gnss(double nominal_time_s, const Fix& fix);

  /// One BMP390 conversion, stamped with SENSORTIME (wraps every 512 s; unwrapped against the IMU's time).
  void baro(double sensortime_s, double pressure_pa);

  /// One line per counter, for the flight computer's summary.
  void print_summary() const;

private:
  void drain_updates();

  std::unique_ptr<Filter> filter_;
  NavigationNoise noise_;
  std::ofstream estimate_;
  std::ofstream updates_;
  double max_delay_s_ = 0.0;
};

}  // namespace hemerion::examples::f16_trim_ecos
