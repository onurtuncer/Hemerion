// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file f16_navigation.cpp
/// @brief See f16_navigation.hpp.

#include "f16_navigation.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <functional>
#include <iomanip>
#include <limits>
#include <map>
#include <numbers>
#include <print>
#include <string_view>

#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/sqrt_filter.h"
#include "log_contract.hpp"

namespace hemerion::examples::f16_trim_ecos
{

namespace
{

namespace gnc = hemerion::gnc;
namespace log_contract = hemerion::examples::log_contract;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kFeetToMetres = 0.3048;
constexpr double kSensortimeWrap_s = 512.0;

/// key=value lines, as the host writes them. Later lines win, so a sidecar appended to twice reads its last value.
std::map<std::string, std::string, std::less<>> read_sidecar(const std::filesystem::path& path)
{
  std::map<std::string, std::string, std::less<>> keys;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line))
  {
    const auto eq = line.find('=');
    if (eq == std::string::npos)
    {
      continue;
    }
    std::string value = line.substr(eq + 1);
    if (!value.empty() && value.back() == '\r')
    {
      value.pop_back();
    }
    keys[line.substr(0, eq)] = value;
  }
  return keys;
}

std::string_view kind_name(gnc::MeasurementKind kind)
{
  switch (kind)
  {
    case gnc::MeasurementKind::kGnssPosition:
      return "gnss_position";
    case gnc::MeasurementKind::kGnssVelocity:
      return "gnss_velocity";
    case gnc::MeasurementKind::kBarometer:
      return "barometer";
    case gnc::MeasurementKind::kMagnetometer:
      return "magnetometer";
  }
  return "unknown";
}

}  // namespace

bool FlightNavigation::start(const std::filesystem::path& run_config,
                             const std::filesystem::path& estimate_csv,
                             const std::filesystem::path& updates_csv,
                             const NavigationNoise& noise,
                             std::string& error)
{
  const auto keys = read_sidecar(run_config);
  const auto number = [&keys, &error](std::string_view key, double& out) {
    const auto it = keys.find(key);
    if (it == keys.end())
    {
      error = "no '" + std::string(key) + "' in the run configuration";
      return false;
    }
    try
    {
      out = std::stod(it->second);
    }
    catch (const std::exception&)
    {
      error = "'" + std::string(key) + "' is not a number: " + it->second;
      return false;
    }
    return true;
  };

  double lat0_deg = 0.0;
  double lon0_deg = 0.0;
  double alt0_ft = 0.0;
  double t0_s = 0.0;
  gnc::GeodeticState init;
  double lat_deg = 0.0;
  double lon_deg = 0.0;
  if (!number(log_contract::kLat0Key, lat0_deg) || !number(log_contract::kLon0Key, lon0_deg) ||
      !number(log_contract::kAlt0FtKey, alt0_ft) || !number(log_contract::kInitTimeKey, t0_s) ||
      !number(log_contract::kInitLatKey, lat_deg) || !number(log_contract::kInitLonKey, lon_deg) ||
      !number(log_contract::kInitAltKey, init.position.height_m) ||
      !number(log_contract::kInitVNorthKey, init.v_ned[0]) || !number(log_contract::kInitVEastKey, init.v_ned[1]) ||
      !number(log_contract::kInitVDownKey, init.v_ned[2]) || !number(log_contract::kInitYawKey, init.yaw_rad) ||
      !number(log_contract::kInitPitchKey, init.pitch_rad) || !number(log_contract::kInitRollKey, init.roll_rad))
  {
    return false;
  }
  init.position.lat_rad = lat_deg * kDeg;
  init.position.lon_rad = lon_deg * kDeg;

  // The frame Aetherion's replay builds from the same keys: origin at the sidecar's lat0/lon0/alt0, NED at t = 0,
  // Earth rotation angle zero there. Replaying this run's logs there and comparing is then like with like.
  const gnc::LciFrame frame =
      gnc::LciFrame::fromGeodetic({ lat0_deg * kDeg, lon0_deg * kDeg, alt0_ft * kFeetToMetres }, 0.0);
  const gnc::SquareRootFilter::State x0 = gnc::stateFromGeodetic(frame, init, t0_s);

  const etl::array<double, gnc::kNoiseDim> qc = gnc::processNoiseDiagonal({});

  auto filter = std::make_unique<Filter>();
  if (!filter->initialise(frame, qc, t0_s, x0, gnc::initialCovarianceUpper(x0, gnc::InitialSigma{})))
  {
    error = "the initial covariance did not factorise";
    return false;
  }

  for (const auto& path : { estimate_csv, updates_csv })
  {
    if (path.has_parent_path())
    {
      std::filesystem::create_directories(path.parent_path());
    }
  }
  estimate_.open(estimate_csv);
  updates_.open(updates_csv);
  if (!estimate_ || !updates_)
  {
    error = "cannot open " + estimate_csv.string() + " or " + updates_csv.string() + " for writing";
    return false;
  }
  estimate_ << log_contract::kNavEstimateHeader << '\n' << std::setprecision(10);
  updates_ << log_contract::kNavUpdatesHeader << '\n' << std::setprecision(10);

  noise_ = noise;
  filter_ = std::move(filter);
  return true;
}

void FlightNavigation::imu(double part_time_s, const float* gyro_rad_s, const float* accel_m_s2)
{
  if (!filter_)
  {
    return;
  }
  gnc::ImuReading reading;
  reading.t_s = part_time_s;
  for (std::size_t i = 0; i < 3; ++i)
  {
    reading.gyro_rad_s[i] = gyro_rad_s[i];
    reading.accel_m_s2[i] = accel_m_s2[i];
  }
  const std::uint32_t before = filter_->counters().imuSamples;
  filter_->addImu(reading);
  drain_updates();
  if (filter_->counters().imuSamples == before)
  {
    return;  // stamped before the initial time, or out of order: counted by the filter
  }

  const gnc::SquareRootFilter& f = filter_->filter();
  std::array<double, gnc::kCovarianceUpperDim> upper{};
  f.covarianceUpper(upper.data());
  const auto variance = gnc::physicalVariance(f.state(), upper.data());
  estimate_ << filter_->time();
  for (const float x : f.state())
  {
    estimate_ << ',' << x;
  }
  for (const double v : variance)
  {
    estimate_ << ',' << std::sqrt(std::fmax(v, 0.0));
  }
  estimate_ << '\n';
}

void FlightNavigation::gnss(double nominal_time_s, const Fix& fix)
{
  if (!filter_)
  {
    return;
  }
  gnc::GnssReading reading;
  reading.position = { fix.latitude_deg * kDeg, fix.longitude_deg * kDeg, fix.altitude_m };
  reading.horizontalSigma_m =
      fix.horizontal_accuracy_m > 0.0 ? fix.horizontal_accuracy_m : noise_.gnss_horizontal_sigma_m;
  reading.verticalSigma_m = fix.vertical_accuracy_m > 0.0 ? fix.vertical_accuracy_m : noise_.gnss_vertical_sigma_m;
  reading.hasVelocity = fix.velocity_valid;
  reading.v_ned = { fix.vel_north_mps, fix.vel_east_mps, fix.vel_down_mps };
  reading.speedSigma_m_s = fix.speed_accuracy_mps > 0.0 ? fix.speed_accuracy_mps : noise_.gnss_speed_sigma_m_s;
  (void)filter_->addGnss(nominal_time_s, reading);  // refusals are counted by the filter
  drain_updates();
}

void FlightNavigation::baro(double sensortime_s, double pressure_pa)
{
  if (!filter_)
  {
    return;
  }
  // SENSORTIME counts on the die and wraps every 512 s: place it in the wrap nearest the IMU's time.
  const double reference = filter_->time();
  const double t = sensortime_s + (kSensortimeWrap_s * std::round((reference - sensortime_s) / kSensortimeWrap_s));
  (void)filter_->addBarometer(t, pressure_pa, noise_.baro_sigma_m);
  drain_updates();
}

void FlightNavigation::drain_updates()
{
  for (const gnc::AppliedUpdate& u : filter_->appliedUpdates())
  {
    updates_ << u.t_s << ',' << u.appliedAtImu_s << ',' << kind_name(u.kind) << ',' << (u.result.applied ? 1 : 0) << ','
             << (u.result.rejected ? 1 : 0) << ',' << u.result.nis << ',' << u.replayedIntervals << '\n';
    max_delay_s_ = std::fmax(max_delay_s_, u.appliedAtImu_s - u.t_s);
  }
  filter_->clearAppliedUpdates();
}

void FlightNavigation::print_summary() const
{
  if (!filter_)
  {
    return;
  }
  const gnc::NavigationCounters& c = filter_->counters();
  std::println("[fc] nav: {} IMU samples propagated ({} skipped before t0 or out of order, {} predict failures)",
               c.imuSamples,
               c.imuOutOfOrder,
               c.predictFailures);
  std::println("[fc] nav: {} updates applied, {} refused by the filter, {} too old for the {}-sample window, "
               "{} dropped on a full buffer",
               c.measurementsApplied,
               c.measurementsRejected,
               c.measurementsTooOld,
               kHistory,
               c.measurementsBufferFull);
  std::println("[fc] nav: {} late measurements rewound over {} IMU intervals in all; latest by {:.3f} s",
               c.rewinds,
               c.replayedIntervals,
               max_delay_s_);
  std::println("[fc] nav: estimate {} ({:.1f} s of GNSS)",
               filter_->validity() == gnc::NavigationValidity::kValid ? "valid" : "NOT VALID, never aligned by GNSS",
               filter_->aidedTime());
}

}  // namespace hemerion::examples::f16_trim_ecos
