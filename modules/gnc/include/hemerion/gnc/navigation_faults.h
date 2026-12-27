// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file navigation_faults.h
/// @brief The innovation gate's account of each sensor, put into the FaultRegistry (TODO-sensor-fusion.md, step 11).
///
/// The filter counts, per sensor, how many measurements in a row the gate stopped (navigation_filter.h,
/// `sensorHealth()`). This header gives each sensor a fault code and raises it while the sensor is unhealthy and clears
/// it with the first measurement that passes. What the health monitor does about an active code is its own business
/// (fault_registry.h): the severity is a warning, because the filter keeps flying on its other sensors and the
/// inertial solution.
#pragma once

#include <cstdint>

#include "hemerion/fault/fault_registry.h"
#include "hemerion/gnc/navigation_filter.h"

namespace hemerion::gnc
{

/// Fault codes of the navigation filter's sensors, in the 0x02xx block.
inline constexpr std::uint16_t kFaultGnssPositionUnhealthy = 0x0201;
inline constexpr std::uint16_t kFaultGnssVelocityUnhealthy = 0x0202;
inline constexpr std::uint16_t kFaultBarometerUnhealthy = 0x0203;
inline constexpr std::uint16_t kFaultMagnetometerUnhealthy = 0x0204;
/// The estimate is not valid: the filter has not been aligned by GNSS (NavigationValidity). Critical, because nothing
/// may fly on it.
inline constexpr std::uint16_t kFaultNavigationNotValid = 0x0205;

/// The fault code of a sensor.
[[nodiscard]] constexpr std::uint16_t navigationFaultCode(MeasurementKind kind)
{
  switch (kind)
  {
    case MeasurementKind::kGnssPosition:
      return kFaultGnssPositionUnhealthy;
    case MeasurementKind::kGnssVelocity:
      return kFaultGnssVelocityUnhealthy;
    case MeasurementKind::kBarometer:
      return kFaultBarometerUnhealthy;
    case MeasurementKind::kMagnetometer:
      return kFaultMagnetometerUnhealthy;
  }
  return 0;
}

/// Register the codes: the sensors' as warnings, "not valid" as critical. Call once at start-up.
[[nodiscard]] inline fault::FaultRegistryError registerNavigationFaults(fault::FaultRegistry& registry)
{
  for (std::size_t k = 0; k < kSensorCount; ++k)
  {
    const fault::FaultRegistryError e =
        registry.register_code(navigationFaultCode(static_cast<MeasurementKind>(k)), fault::FaultSeverity::kWarning);
    if (e != fault::FaultRegistryError::kNone)
      return e;
  }
  return registry.register_code(kFaultNavigationNotValid, fault::FaultSeverity::kCritical);
}

/// Raise the code of every unhealthy sensor, and "not valid" while the estimate is not; clear the others. Call after
/// the measurements of a step have been handed to the filter.
template <std::size_t kHistory, std::size_t kMeasurements, std::size_t kApplied>
inline void updateNavigationFaults(const NavigationFilter<kHistory, kMeasurements, kApplied>& filter,
                                   fault::FaultRegistry& registry)
{
  for (std::size_t k = 0; k < kSensorCount; ++k)
  {
    const auto kind = static_cast<MeasurementKind>(k);
    // raise() and clear() fail only for a code that was never registered: nothing to do about it here.
    if (filter.sensorHealth(kind).unhealthy)
      (void)registry.raise(navigationFaultCode(kind));
    else
      (void)registry.clear(navigationFaultCode(kind));
  }
  if (filter.validity() == NavigationValidity::kValid)
    (void)registry.clear(kFaultNavigationNotValid);
  else
    (void)registry.raise(kFaultNavigationNotValid);
}

}  // namespace hemerion::gnc
