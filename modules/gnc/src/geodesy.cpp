// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file geodesy.cpp
/// @brief Implements hemerion/gnc/geodesy.h.

#include "hemerion/gnc/geodesy.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include <etl/array.h>

#include "FlightSafe.hpp"

namespace hemerion::gnc
{

HEMERION_FLIGHT_SAFE_BEGIN;

namespace
{
/// US 1976 standard atmosphere layers, as Aetherion/Environment/Atmosphere.h tabulates them.
namespace us1976
{
constexpr std::size_t kLayers = 8;
constexpr etl::array<double, kLayers> kHb_km = { 0.0, 11.0, 20.0, 32.0, 47.0, 51.0, 71.0, 84.852 };
constexpr etl::array<double, kLayers> kTb_K = { 288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65, 186.946 };
constexpr etl::array<double, kLayers> kPb_Pa = {
  101325.0, 22632.1, 5474.89, 868.019, 110.906, 66.9389, 3.95642, 0.3734
};
constexpr etl::array<double, kLayers> kLb_K_per_km = { -6.5, 0.0, 1.0, 2.8, 0.0, -2.8, -2.0, 0.0 };
constexpr double kG0 = 9.80665;
constexpr double kR = 287.05287;
/// Geopotential reference radius of the model.
constexpr double kRe = 6356766.0;
/// Geometric height of the model's ceiling; geopotentially still inside layer 6.
constexpr double kCeiling_m = 84852.0;

/// Pressure of layer b at geopotential height H (metres).
double layerPressure(std::size_t b, double H)
{
  const double Hb = kHb_km[b] * 1000.0;
  const double Tb = kTb_K[b];
  const double Lb = kLb_K_per_km[b] * 1.0e-3;
  if (Lb == 0.0)
    return kPb_Pa[b] * std::exp(-kG0 * (H - Hb) / (kR * Tb));
  return kPb_Pa[b] * std::pow((Tb + Lb * (H - Hb)) / Tb, -kG0 / (kR * Lb));
}
}  // namespace us1976
}  // namespace

Mat3 multiply(const Mat3& a, const Mat3& b)
{
  Mat3 out{};
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t c = 0; c < 3; ++c)
    {
      double s = 0.0;
      for (std::size_t k = 0; k < 3; ++k)
        s += at(a, r, k) * at(b, k, c);
      at(out, r, c) = s;
    }
  return out;
}

Mat3 multiplyTransposed(const Mat3& a, const Mat3& b)
{
  Mat3 out{};
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t c = 0; c < 3; ++c)
    {
      double s = 0.0;
      for (std::size_t k = 0; k < 3; ++k)
        s += at(a, k, r) * at(b, k, c);
      at(out, r, c) = s;
    }
  return out;
}

Vec3 multiply(const Mat3& m, const Vec3& v)
{
  Vec3 out{};
  for (std::size_t r = 0; r < 3; ++r)
    out[r] = at(m, r, 0) * v[0] + at(m, r, 1) * v[1] + at(m, r, 2) * v[2];
  return out;
}

Vec3 multiplyTransposed(const Mat3& m, const Vec3& v)
{
  Vec3 out{};
  for (std::size_t c = 0; c < 3; ++c)
    out[c] = at(m, 0, c) * v[0] + at(m, 1, c) * v[1] + at(m, 2, c) * v[2];
  return out;
}

Vec3 geodeticToEcef(double lat_rad, double lon_rad, double height_m)
{
  const double sLat = std::sin(lat_rad);
  const double cLat = std::cos(lat_rad);
  const double sLon = std::sin(lon_rad);
  const double cLon = std::cos(lon_rad);
  const double N = wgs84::kSemiMajorAxis_m / std::sqrt(1.0 - wgs84::kEccentricitySq * sLat * sLat);
  const double horizontal = (N + height_m) * cLat;
  return { horizontal * cLon, horizontal * sLon, (N * (1.0 - wgs84::kEccentricitySq) + height_m) * sLat };
}

Mat3 rotationEcefFromNed(double lat_rad, double lon_rad)
{
  const double sLat = std::sin(lat_rad);
  const double cLat = std::cos(lat_rad);
  const double sLon = std::sin(lon_rad);
  const double cLon = std::cos(lon_rad);
  // Columns N, E, D.
  return { -sLat * cLon, -sLon, -cLat * cLon,  //
           -sLat * sLon, cLon,  -cLat * sLon,  //
           cLat,         0.0,   -sLat };
}

Mat3 rotationEciFromEcef(double era_rad)
{
  const double c = std::cos(era_rad);
  const double s = std::sin(era_rad);
  return { c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0 };
}

Mat3 rotationNedFromBody(double yaw_rad, double pitch_rad, double roll_rad)
{
  const double cy = std::cos(yaw_rad);
  const double sy = std::sin(yaw_rad);
  const double cp = std::cos(pitch_rad);
  const double sp = std::sin(pitch_rad);
  const double cr = std::cos(roll_rad);
  const double sr = std::sin(roll_rad);
  // Rz(yaw) Ry(pitch) Rx(roll).
  return { cy * cp,
           cy * sp * sr - sy * cr,
           cy * sp * cr + sy * sr,  //
           sy * cp,
           sy * sp * sr + cy * cr,
           sy * sp * cr - cy * sr,  //
           -sp,
           cp * sr,
           cp * cr };
}

double pressureAltitude_m(double pressure_pa)
{
  using namespace us1976;
  // Above the ceiling the model decays pressure exponentially in geometric height from its value there, with the scale
  // height of the ceiling temperature.
  const double ceilingGeopotential = kRe * kCeiling_m / (kRe + kCeiling_m);
  const double pCeiling = layerPressure(6, ceilingGeopotential);
  if (pressure_pa < pCeiling)
  {
    const double scaleHeight = kR * kTb_K[7] / kG0;
    return kCeiling_m + scaleHeight * std::log(pCeiling / pressure_pa);
  }

  std::size_t b = 0;
  while (b + 1 < 7 && pressure_pa <= kPb_Pa[b + 1])
    ++b;

  const double Hb = kHb_km[b] * 1000.0;
  const double Tb = kTb_K[b];
  const double Pb = kPb_Pa[b];
  const double Lb = kLb_K_per_km[b] * 1.0e-3;

  double H = 0.0;
  if (Lb == 0.0)
    H = Hb - kR * Tb / kG0 * std::log(pressure_pa / Pb);
  else
    H = Hb + (Tb * std::pow(pressure_pa / Pb, -Lb * kR / kG0) - Tb) / Lb;

  return kRe * H / (kRe - H);
}

Vec3 ecefToGeodetic(const Vec3& r_E)
{
  const double a = wgs84::kSemiMajorAxis_m;
  const double e2 = wgs84::kEccentricitySq;
  const double b = a * std::sqrt(1.0 - e2);
  const double ep2 = (a * a - b * b) / (b * b);
  const double p = std::hypot(r_E[0], r_E[1]);
  const double lon = std::atan2(r_E[1], r_E[0]);
  // Bowring's parametric-latitude start, then refined: each pass recomputes the parametric latitude from the
  // current geodetic one.
  double beta = std::atan2(r_E[2] * a, p * b);
  double lat = 0.0;
  for (int i = 0; i < 3; ++i)
  {
    const double sb = std::sin(beta);
    const double cb = std::cos(beta);
    lat = std::atan2(r_E[2] + ep2 * b * sb * sb * sb, p - e2 * a * cb * cb * cb);
    beta = std::atan2((1.0 - wgs84::kFlattening) * std::sin(lat), std::cos(lat));
  }
  const double sl = std::sin(lat);
  const double n = a / std::sqrt(1.0 - e2 * sl * sl);
  // Away from the poles from the horizontal distance; near them from the vertical one.
  const double height = (std::fabs(std::cos(lat)) > 1e-3) ? p / std::cos(lat) - n : r_E[2] / sl - n * (1.0 - e2);
  return { lat, lon, height };
}

Vec3 eulerFromRotationNedFromBody(const Mat3& R_NB)
{
  // R = Rz(yaw) Ry(pitch) Rx(roll): R20 = -sin(pitch), R21 = cos(pitch) sin(roll), R22 = cos(pitch) cos(roll),
  // R10 = sin(yaw) cos(pitch), R00 = cos(yaw) cos(pitch).
  const double pitch = std::asin(std::clamp(-at(R_NB, 2, 0), -1.0, 1.0));
  const double yaw = std::atan2(at(R_NB, 1, 0), at(R_NB, 0, 0));
  const double roll = std::atan2(at(R_NB, 2, 1), at(R_NB, 2, 2));
  return { yaw, pitch, roll };
}

HEMERION_FLIGHT_SAFE_END;

}  // namespace hemerion::gnc
