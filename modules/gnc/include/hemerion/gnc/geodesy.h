// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file geodesy.h
/// @brief WGS-84 geodesy, Earth rotation and pressure altitude for the navigation filter's measurement preprocessing.
///
/// The generated filter (hemerion_ekf.h) works in the launch-centred inertial frame and takes its measurements there;
/// a receiver reports geodetic position and NED velocity, a barometer reports pressure. Turning one into the other is
/// this file and lci_frame.h, hand-written on Hemerion's side because the generated code deliberately stops at the
/// filter's own frame. Every function here transcribes the one Aetherion's reference filter and replay harness use
/// (Aetherion/Coordinate/LocalToInertial.h, Estimation/Replay/TruthState.h, Estimation/MeasurementModels.h at
/// eb787c2), and test_gnc_conversions.cpp checks them against values printed by that code.
///
/// Double precision throughout, fixed-size, no heap: this is preprocessing, done once per measurement, and an ECEF
/// position needs more than float32's 24 bits to stay at the metre level.
#pragma once

#include <cstddef>

#include <etl/array.h>

namespace hemerion::gnc
{

/// A 3-vector.
using Vec3 = etl::array<double, 3>;
/// A 3 x 3 matrix, row-major.
using Mat3 = etl::array<double, 9>;

/// WGS-84, as Aetherion/Environment/WGS84.h defines it.
namespace wgs84
{
inline constexpr double kSemiMajorAxis_m = 6378137.0;
inline constexpr double kFlattening = 1.0 / 298.257223563;
inline constexpr double kEccentricitySq = kFlattening * (2.0 - kFlattening);
inline constexpr double kRotationRate_rad_s = 7.2921150e-5;
}  // namespace wgs84

/// Element (r, c) of a row-major 3 x 3 matrix.
[[nodiscard]] constexpr double& at(Mat3& m, std::size_t r, std::size_t c) { return m[3 * r + c]; }
/// Element (r, c) of a row-major 3 x 3 matrix.
[[nodiscard]] constexpr double at(const Mat3& m, std::size_t r, std::size_t c) { return m[3 * r + c]; }

/// a b.
[[nodiscard]] Mat3 multiply(const Mat3& a, const Mat3& b);
/// a^T b.
[[nodiscard]] Mat3 multiplyTransposed(const Mat3& a, const Mat3& b);
/// m v.
[[nodiscard]] Vec3 multiply(const Mat3& m, const Vec3& v);
/// m^T v.
[[nodiscard]] Vec3 multiplyTransposed(const Mat3& m, const Vec3& v);

/// ECEF position of a geodetic point (latitude and longitude in radians, height above the ellipsoid in metres).
[[nodiscard]] Vec3 geodeticToEcef(double lat_rad, double lon_rad, double height_m);

/// Geodetic latitude, longitude [rad] and height above the ellipsoid [m] of an ECEF position: Bowring's method with
/// three refinements, which converges to well under a millimetre anywhere between the Earth's centre region and orbit.
[[nodiscard]] Vec3 ecefToGeodetic(const Vec3& r_E);

/// ZYX Euler angles (yaw, pitch, roll) [rad] of a rotation body -> NED: the inverse of rotationNedFromBody, with pitch
/// in [-pi/2, pi/2] and yaw and roll in (-pi, pi].
[[nodiscard]] Vec3 eulerFromRotationNedFromBody(const Mat3& R_NB);

/// Rotation NED(lat, lon) -> ECEF: its columns are the north, east and down axes in ECEF.
[[nodiscard]] Mat3 rotationEcefFromNed(double lat_rad, double lon_rad);

/// Rotation ECEF -> ECI at Earth rotation angle era: a rotation by +era about z.
[[nodiscard]] Mat3 rotationEciFromEcef(double era_rad);

/// Rotation body -> NED from ZYX Euler angles (yaw about down, then pitch, then roll).
[[nodiscard]] Mat3 rotationNedFromBody(double yaw_rad, double pitch_rad, double roll_rad);

/// Pressure altitude [m] of a static pressure on a standard day: the exact inverse of the US 1976 standard atmosphere,
/// layer by layer, geopotential converted to geometric height. Above sea-level pressure the tropospheric layer is
/// extrapolated downwards (a negative pressure altitude); below the model's 84.852 km ceiling its isothermal decay is
/// inverted. Aetherion's Estimation::pressureAltitude_m, which is what its reference filter feeds the barometer
/// measurement model.
[[nodiscard]] double pressureAltitude_m(double pressure_pa);

}  // namespace hemerion::gnc
