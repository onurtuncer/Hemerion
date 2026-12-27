// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file gpsOutage.hpp
/// @brief A scripted loss of the fix: jamming, or an antenna without a view of the sky.
///
/// The receiver keeps closing its epochs and sending NAV-PVT, without a fix, as a real one does. The error model keeps
/// drawing, so what follows the outage is the same as in a run without one.
///
/// Host-only, like the rest of this directory.
#pragma once

#include "Hemerion/gps/fmu/gpsDynamicsModel.hpp"
#include "Hemerion/gps/gpsTypes.hpp"

namespace hemerion::sensors::gps::fmu
{

/// No fix for epochs valid in [start_s, end_s). The default is no outage.
struct GpsOutage
{
  double start_s = 0.0;
  double end_s = 0.0;

  [[nodiscard]] constexpr bool covers(double t_s) const { return t_s >= start_s && t_s < end_s; }

  /// Take the fix away if the outage covers its validity time. Returns whether it did.
  bool apply(double t_s, GpsFix& fix) const
  {
    if (!covers(t_s))
      return false;
    invalidate_fix(fix);
    return true;
  }
};

}  // namespace hemerion::sensors::gps::fmu
