// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file lci_frame.h
/// @brief The launch-centred inertial (LCI) frame and the conversions of receiver and barometer readings into the
///        filter's measurements.
///
/// LCI: origin at the launch point, axes equal to local NED at t0, then frozen in inertial space (Aetherion
/// doc/sensor_fusion.rst, "Navigation frame"). With W the ECI frame,
///
///   r_W0 = R_WE(t0) r_E(lat0, lon0, h0),   R_WL = R_WE(t0) R_EN(lat0, lon0),   p = R_WL^T (r_W - r_W0).
///
/// A measurement taken t seconds after the frame epoch maps through the Earth rotation angle era(t) = era0 + w_e t,
/// so the clock the measurement is stamped with matters: a timing error dt rotates the mapping by w_e dt, about
/// 0.47 m per millisecond at the Earth's radius.
///
/// Transcribed from Aetherion's LciFrame.h, MeasurementModels.h (gnssPositionLci, gnssVelocityLci, nedToLci),
/// Replay/TruthState.h (truthToState) and EKF.h (covarianceFromPhysical), at eb787c2; the last one, left-invariant, at
/// 831b9f0.
#pragma once

#include <cstddef>

#include <etl/array.h>

#include "hemerion/gnc/geodesy.h"
#include "hemerion/gnc/sqrt_filter.h"

namespace hemerion::gnc
{

/// Number of values in the upper triangle of the error-state covariance.
inline constexpr std::size_t kCovarianceUpperDim = kErrorDim * (kErrorDim + 1) / 2;

/// A receiver's geodetic fix: WGS-84 latitude and longitude in radians, height above the ellipsoid in metres.
struct GeodeticPosition
{
  double lat_rad = 0.0;
  double lon_rad = 0.0;
  double height_m = 0.0;
};

/// A measurement in LCI, as the filter's update functions take it (single precision, covariance row-major).
struct LciMeasurement
{
  etl::array<float, 3> y{};
  etl::array<float, 9> cov{};
};

/// The navigation frame.
class LciFrame
{
public:
  /// Frame from the geodetic launch point and the Earth rotation angle at t0.
  [[nodiscard]] static LciFrame fromGeodetic(const GeodeticPosition& origin, double era0_rad);

  /// Earth rotation angle t seconds after the frame epoch.
  [[nodiscard]] double earthRotationAngle(double t_since_t0_s) const;

  /// ECI position of the origin, then R_WL row-major: the generated code's frame input (HEMERION_EKF_FRAME_*).
  [[nodiscard]] etl::array<double, kFrameDim> packed() const;

  /// LCI position of an ECI position.
  [[nodiscard]] Vec3 toLci(const Vec3& r_W) const;
  /// An ECI direction resolved in LCI.
  [[nodiscard]] Vec3 rotateToLci(const Vec3& u_W) const;

  [[nodiscard]] const Vec3& originEci() const { return r_W0_; }
  /// LCI -> ECI.
  [[nodiscard]] const Mat3& rotation() const { return R_WL_; }

  /// LCI position of a geodetic point at time t.
  [[nodiscard]] Vec3 positionLci(const GeodeticPosition& g, double t_s) const;
  /// Inertial velocity, resolved in LCI, of a point at g moving at v_ned relative to the Earth, at time t. Adds the
  /// Earth-rate term w_e x r: an aircraft at rest on the ground moves at several hundred metres per second in LCI.
  [[nodiscard]] Vec3 velocityLci(const GeodeticPosition& g, const Vec3& v_ned, double t_s) const;
  /// Rotation NED(g) -> LCI at time t, for mapping a receiver's NED accuracies: Sigma_L = C Sigma_NED C^T.
  [[nodiscard]] Mat3 nedToLci(const GeodeticPosition& g, double t_s) const;

private:
  Vec3 r_W0_{};
  Mat3 R_WL_{ 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
  double era0_rad_ = 0.0;
};

/// A receiver's fix in the form it arrives: geodetic position, NED velocity and the receiver's own accuracies.
struct GnssReading
{
  GeodeticPosition position;
  Vec3 v_ned{};
  bool hasVelocity = false;
  double horizontalSigma_m = 0.0;
  double verticalSigma_m = 0.0;
  double speedSigma_m_s = 0.0;
};

/// GNSS position measurement in LCI at validity time t: y = p, Sigma = C diag(sh^2, sh^2, sv^2) C^T.
[[nodiscard]] LciMeasurement gnssPositionMeasurement(const LciFrame& frame, const GnssReading& fix, double t_s);
/// GNSS velocity measurement in LCI at validity time t: y = v (inertial), Sigma = C sigma^2 I C^T.
[[nodiscard]] LciMeasurement gnssVelocityMeasurement(const LciFrame& frame, const GnssReading& fix, double t_s);

/// A navigation state given the way a truth log or an alignment gives it: geodetic position, NED velocity relative to
/// the Earth, ZYX Euler angles body -> local NED.
struct GeodeticState
{
  GeodeticPosition position;
  Vec3 v_ned{};
  double yaw_rad = 0.0;
  double pitch_rad = 0.0;
  double roll_rad = 0.0;
};

/// The filter's packed nominal state (attitude R_LB row-major, inertial velocity and position in LCI) at time t, with
/// zero biases. Aetherion's Replay::truthToState.
[[nodiscard]] SquareRootFilter::State stateFromGeodetic(const LciFrame& frame, const GeodeticState& g, double t_s);

/// The other direction: an estimate read out the way a guidance law or a display wants it -- geodetic position, NED
/// velocity relative to the Earth, ZYX Euler angles body -> NED -- at time t. The exact inverse of stateFromGeodetic
/// (biases are not part of it).
[[nodiscard]] GeodeticState geodeticFromState(const LciFrame& frame, const SquareRootFilter::State& x, double t_s);

/// A magnetic field given in the local NED axes, resolved in LCI at the state's position at time t: the reference field
/// SquareRootFilter::updateMagnetometer() takes. Units pass through. Aetherion's MeasurementModels::nedToLci.
[[nodiscard]] Vec3
magneticFieldLci(const LciFrame& frame, const SquareRootFilter::State& x, const Vec3& field_ned, double t_s);

/// Continuous process-noise densities. The defaults are Aetherion's replay defaults (ReplayOptions::noise) for
/// Hemerion's IMU, whatever its rate; the magnetometer bias walk is Hemerion's (doc/explanation/gnc_navigation.rst).
struct NoiseDensity
{
  double gyro = 2e-4;           ///< [rad/s/sqrt(Hz)]
  double accel = 5e-3;          ///< [m/s^2/sqrt(Hz)]
  double gyroBiasWalk = 2e-6;   ///< [rad/s/sqrt(s)]
  double accelBiasWalk = 2e-5;  ///< [m/s^2/sqrt(s)]
  double baroBiasWalk = 0.05;   ///< [m/sqrt(s)]
  double magBiasWalk = 1e-3;    ///< [uT/sqrt(s)]
};

/// The filter's qcDiag: the densities squared, in the generated configuration's noise order.
[[nodiscard]] etl::array<double, kNoiseDim> processNoiseDiagonal(const NoiseDensity& density);

/// One-sigma uncertainties of an initial state, in physical coordinates: world-frame (LCI) attitude error, velocity
/// and position errors, then the bias blocks. The defaults are Aetherion's replay defaults
/// (Replay::detail::defaultInitialSigma); the magnetometer bias is the residual hard iron of a clean installation.
struct InitialSigma
{
  double attitude_rad = 0.017453292519943295;  // 1 deg
  double velocity_m_s = 1.0;
  double position_m = 10.0;
  double gyroBias_rad_s = 2e-3;
  double accelBias_m_s2 = 0.05;
  double baroBias_m = 20.0;
  double magBias_ut = 2.0;
};

/// Initial covariance, upper triangle row by row, in the left-invariant error coordinates the filter carries, mapped
/// from a diagonal one in physical coordinates at state x: P = J P_phys J^T, where phi, nu and rho are the attitude,
/// velocity and position errors in body axes, J = blockdiag(R^T, R^T, R^T, I) (Aetherion's
/// InvariantEKF::covarianceFromPhysical).
[[nodiscard]] etl::array<double, kCovarianceUpperDim> initialCovarianceUpper(const SquareRootFilter::State& x,
                                                                             const InitialSigma& sigma);

/// The other direction, for the log: the diagonal of the covariance in physical coordinates (world-frame attitude
/// error, velocity and position errors, then the bias blocks), P_phys = J^-1 P J^-T, from the filter's upper triangle
/// at state x. Its square roots are what a truth error is compared against.
[[nodiscard]] etl::array<double, kErrorDim> physicalVariance(const SquareRootFilter::State& x, const double* PUpper);

}  // namespace hemerion::gnc
