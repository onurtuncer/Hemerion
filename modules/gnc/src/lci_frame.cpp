// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file lci_frame.cpp
/// @brief Implements hemerion/gnc/lci_frame.h.

#include "hemerion/gnc/lci_frame.h"

#include <cstddef>

#include <etl/array.h>

#include "FlightSafe.hpp"
#include "hemerion/gnc/geodesy.h"
#include "hemerion/gnc/sqrt_filter.h"
#include "hemerion_ekf.h"

namespace hemerion::gnc
{

HEMERION_FLIGHT_SAFE_BEGIN;

namespace
{
/// Sigma_L = C diag(d) C^T, in single precision for the filter.
etl::array<float, 9> rotateDiagonalCovariance(const Mat3& C, const Vec3& diagonal)
{
  etl::array<float, 9> out{};
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t c = 0; c < 3; ++c)
    {
      double s = 0.0;
      for (std::size_t k = 0; k < 3; ++k)
        s += at(C, r, k) * diagonal[k] * at(C, c, k);
      out[3 * r + c] = static_cast<float>(s);
    }
  return out;
}

etl::array<float, 3> toFloat(const Vec3& v)
{
  return { static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2]) };
}

/// [v]x, row-major.
Mat3 skew(const Vec3& v) { return { 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0 }; }
}  // namespace

LciFrame LciFrame::fromGeodetic(const GeodeticPosition& origin, double era0_rad)
{
  LciFrame f;
  f.era0_rad_ = era0_rad;
  const Mat3 R_WE = rotationEciFromEcef(era0_rad);
  f.r_W0_ = multiply(R_WE, geodeticToEcef(origin.lat_rad, origin.lon_rad, origin.height_m));
  f.R_WL_ = multiply(R_WE, rotationEcefFromNed(origin.lat_rad, origin.lon_rad));
  return f;
}

double LciFrame::earthRotationAngle(double t_since_t0_s) const
{
  return era0_rad_ + wgs84::kRotationRate_rad_s * t_since_t0_s;
}

etl::array<double, kFrameDim> LciFrame::packed() const
{
  etl::array<double, kFrameDim> out{};
  for (std::size_t i = 0; i < 3; ++i)
    out[HEMERION_EKF_FRAME_ORIGIN + i] = r_W0_[i];
  for (std::size_t i = 0; i < 9; ++i)
    out[HEMERION_EKF_FRAME_ROTATION + i] = R_WL_[i];
  return out;
}

Vec3 LciFrame::toLci(const Vec3& r_W) const
{
  return multiplyTransposed(R_WL_, Vec3{ r_W[0] - r_W0_[0], r_W[1] - r_W0_[1], r_W[2] - r_W0_[2] });
}

Vec3 LciFrame::rotateToLci(const Vec3& u_W) const { return multiplyTransposed(R_WL_, u_W); }

Vec3 LciFrame::positionLci(const GeodeticPosition& g, double t_s) const
{
  const Vec3 r_E = geodeticToEcef(g.lat_rad, g.lon_rad, g.height_m);
  return toLci(multiply(rotationEciFromEcef(earthRotationAngle(t_s)), r_E));
}

Vec3 LciFrame::velocityLci(const GeodeticPosition& g, const Vec3& v_ned, double t_s) const
{
  const Vec3 r_E = geodeticToEcef(g.lat_rad, g.lon_rad, g.height_m);
  const Vec3 v_E = multiply(rotationEcefFromNed(g.lat_rad, g.lon_rad), v_ned);
  const double w = wgs84::kRotationRate_rad_s;
  const Vec3 v_inertial_E{ v_E[0] - w * r_E[1], v_E[1] + w * r_E[0], v_E[2] };  // + w_e x r_E
  return rotateToLci(multiply(rotationEciFromEcef(earthRotationAngle(t_s)), v_inertial_E));
}

Mat3 LciFrame::nedToLci(const GeodeticPosition& g, double t_s) const
{
  const Mat3 R_WN = multiply(rotationEciFromEcef(earthRotationAngle(t_s)), rotationEcefFromNed(g.lat_rad, g.lon_rad));
  return multiplyTransposed(R_WL_, R_WN);
}

LciMeasurement gnssPositionMeasurement(const LciFrame& frame, const GnssReading& fix, double t_s)
{
  const double sh = fix.horizontalSigma_m;
  const double sv = fix.verticalSigma_m;
  LciMeasurement m;
  m.y = toFloat(frame.positionLci(fix.position, t_s));
  m.cov = rotateDiagonalCovariance(frame.nedToLci(fix.position, t_s), Vec3{ sh * sh, sh * sh, sv * sv });
  return m;
}

LciMeasurement gnssVelocityMeasurement(const LciFrame& frame, const GnssReading& fix, double t_s)
{
  const double s2 = fix.speedSigma_m_s * fix.speedSigma_m_s;
  LciMeasurement m;
  m.y = toFloat(frame.velocityLci(fix.position, fix.v_ned, t_s));
  m.cov = rotateDiagonalCovariance(frame.nedToLci(fix.position, t_s), Vec3{ s2, s2, s2 });
  return m;
}

SquareRootFilter::State stateFromGeodetic(const LciFrame& frame, const GeodeticState& g, double t_s)
{
  const Mat3 R_LB = multiplyTransposed(frame.rotation(),
                                       multiply(rotationEciFromEcef(frame.earthRotationAngle(t_s)),
                                                multiply(rotationEcefFromNed(g.position.lat_rad, g.position.lon_rad),
                                                         rotationNedFromBody(g.yaw_rad, g.pitch_rad, g.roll_rad))));
  const Vec3 v = frame.velocityLci(g.position, g.v_ned, t_s);
  const Vec3 p = frame.positionLci(g.position, t_s);

  SquareRootFilter::State x{};
  for (std::size_t i = 0; i < 9; ++i)
    x[HEMERION_EKF_STATE_ATTITUDE + i] = R_LB[i];
  for (std::size_t i = 0; i < 3; ++i)
  {
    x[HEMERION_EKF_STATE_VELOCITY + i] = v[i];
    x[HEMERION_EKF_STATE_POSITION + i] = p[i];
  }
  return x;  // biases zero
}

GeodeticState geodeticFromState(const LciFrame& frame, const SquareRootFilter::State& x, double t_s)
{
  Mat3 R_LB{};
  Vec3 v_L{};
  Vec3 p_L{};
  for (std::size_t i = 0; i < 9; ++i)
    R_LB[i] = x[HEMERION_EKF_STATE_ATTITUDE + i];
  for (std::size_t i = 0; i < 3; ++i)
  {
    v_L[i] = x[HEMERION_EKF_STATE_VELOCITY + i];
    p_L[i] = x[HEMERION_EKF_STATE_POSITION + i];
  }
  // LCI -> ECI -> ECEF at t.
  const Mat3 R_WE = rotationEciFromEcef(frame.earthRotationAngle(t_s));
  const Vec3 p_W0 = multiply(frame.rotation(), p_L);
  const Vec3 r_W{ p_W0[0] + frame.originEci()[0], p_W0[1] + frame.originEci()[1], p_W0[2] + frame.originEci()[2] };
  const Vec3 r_E = multiplyTransposed(R_WE, r_W);
  const Vec3 v_inertial_E = multiplyTransposed(R_WE, multiply(frame.rotation(), v_L));
  const double w = wgs84::kRotationRate_rad_s;
  const Vec3 v_E{ v_inertial_E[0] + w * r_E[1], v_inertial_E[1] - w * r_E[0], v_inertial_E[2] };  // - w_e x r_E

  const Vec3 geodetic = ecefToGeodetic(r_E);
  const Mat3 R_EN = rotationEcefFromNed(geodetic[0], geodetic[1]);
  const Mat3 R_NB = multiplyTransposed(R_EN, multiplyTransposed(R_WE, multiply(frame.rotation(), R_LB)));
  const Vec3 euler = eulerFromRotationNedFromBody(R_NB);

  GeodeticState g;
  g.position = { geodetic[0], geodetic[1], geodetic[2] };
  g.v_ned = multiplyTransposed(R_EN, v_E);
  g.yaw_rad = euler[0];
  g.pitch_rad = euler[1];
  g.roll_rad = euler[2];
  return g;
}

Vec3 magneticFieldLci(const LciFrame& frame, const SquareRootFilter::State& x, const Vec3& field_ned, double t_s)
{
  Vec3 r_W = multiply(frame.rotation(),
                      Vec3{ x[HEMERION_EKF_STATE_POSITION + 0],
                            x[HEMERION_EKF_STATE_POSITION + 1],
                            x[HEMERION_EKF_STATE_POSITION + 2] });
  for (std::size_t i = 0; i < 3; ++i)
    r_W[i] += frame.originEci()[i];
  const Vec3 g = ecefToGeodetic(multiplyTransposed(rotationEciFromEcef(frame.earthRotationAngle(t_s)), r_W));
  return multiply(frame.nedToLci({ g[0], g[1], g[2] }, t_s), field_ned);
}

etl::array<double, kNoiseDim> processNoiseDiagonal(const NoiseDensity& density)
{
  etl::array<double, kNoiseDim> qc{};
  for (std::size_t i = 0; i < 3; ++i)
  {
    qc[HEMERION_EKF_NOISE_GYRO_OFFSET + i] = density.gyro * density.gyro;
    qc[HEMERION_EKF_NOISE_ACCEL_OFFSET + i] = density.accel * density.accel;
    qc[HEMERION_EKF_NOISE_GYRO_BIAS_WALK_OFFSET + i] = density.gyroBiasWalk * density.gyroBiasWalk;
    qc[HEMERION_EKF_NOISE_ACCEL_BIAS_WALK_OFFSET + i] = density.accelBiasWalk * density.accelBiasWalk;
    qc[HEMERION_EKF_NOISE_MAG_BIAS_WALK_OFFSET + i] = density.magBiasWalk * density.magBiasWalk;
  }
  qc[HEMERION_EKF_NOISE_BARO_BIAS_WALK_OFFSET] = density.baroBiasWalk * density.baroBiasWalk;
  return qc;
}

etl::array<double, kCovarianceUpperDim> initialCovarianceUpper(const SquareRootFilter::State& x,
                                                               const InitialSigma& sigma)
{
  constexpr std::size_t n = kErrorDim;
  constexpr std::size_t iPhi = HEMERION_EKF_BLOCK_NAV_CORE_OFFSET + HEMERION_EKF_ERROR_ATTITUDE;
  constexpr std::size_t iNu = HEMERION_EKF_BLOCK_NAV_CORE_OFFSET + HEMERION_EKF_ERROR_VELOCITY;
  constexpr std::size_t iRho = HEMERION_EKF_BLOCK_NAV_CORE_OFFSET + HEMERION_EKF_ERROR_POSITION;

  etl::array<double, n> variance{};
  for (std::size_t i = 0; i < 3; ++i)
  {
    variance[iPhi + i] = sigma.attitude_rad * sigma.attitude_rad;
    variance[iNu + i] = sigma.velocity_m_s * sigma.velocity_m_s;
    variance[iRho + i] = sigma.position_m * sigma.position_m;
    variance[HEMERION_EKF_BLOCK_GYRO_BIAS_OFFSET + i] = sigma.gyroBias_rad_s * sigma.gyroBias_rad_s;
    variance[HEMERION_EKF_BLOCK_ACCEL_BIAS_OFFSET + i] = sigma.accelBias_m_s2 * sigma.accelBias_m_s2;
  }
  variance[HEMERION_EKF_BLOCK_BARO_BIAS_OFFSET] = sigma.baroBias_m * sigma.baroBias_m;
  for (std::size_t i = 0; i < 3; ++i)
    variance[HEMERION_EKF_BLOCK_MAG_BIAS_OFFSET + i] = sigma.magBias_ut * sigma.magBias_ut;

  // J = I with J[nu, phi] = [v]x and J[rho, phi] = [p]x; P = J diag(variance) J^T.
  const Vec3 v{ x[HEMERION_EKF_STATE_VELOCITY + 0],
                x[HEMERION_EKF_STATE_VELOCITY + 1],
                x[HEMERION_EKF_STATE_VELOCITY + 2] };
  const Vec3 p{ x[HEMERION_EKF_STATE_POSITION + 0],
                x[HEMERION_EKF_STATE_POSITION + 1],
                x[HEMERION_EKF_STATE_POSITION + 2] };
  etl::array<double, n * n> J{};
  for (std::size_t i = 0; i < n; ++i)
    J[i * n + i] = 1.0;
  const Mat3 sv = skew(v);
  const Mat3 sp = skew(p);
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t c = 0; c < 3; ++c)
    {
      J[(iNu + r) * n + iPhi + c] = at(sv, r, c);
      J[(iRho + r) * n + iPhi + c] = at(sp, r, c);
    }

  etl::array<double, kCovarianceUpperDim> out{};
  std::size_t k = 0;
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = i; j < n; ++j, ++k)
    {
      double s = 0.0;
      for (std::size_t m = 0; m < n; ++m)
        s += J[i * n + m] * variance[m] * J[j * n + m];
      out[k] = s;
    }
  return out;
}

etl::array<double, kErrorDim> physicalVariance(const SquareRootFilter::State& x, const double* PUpper)
{
  constexpr std::size_t n = kErrorDim;
  constexpr std::size_t iPhi = HEMERION_EKF_BLOCK_NAV_CORE_OFFSET + HEMERION_EKF_ERROR_ATTITUDE;
  constexpr std::size_t iNu = HEMERION_EKF_BLOCK_NAV_CORE_OFFSET + HEMERION_EKF_ERROR_VELOCITY;
  constexpr std::size_t iRho = HEMERION_EKF_BLOCK_NAV_CORE_OFFSET + HEMERION_EKF_ERROR_POSITION;

  etl::array<double, n * n> P{};
  std::size_t k = 0;
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = i; j < n; ++j, ++k)
    {
      P[i * n + j] = PUpper[k];
      P[j * n + i] = PUpper[k];
    }

  // J^-1 = I with J^-1[nu, phi] = -[v]x and J^-1[rho, phi] = -[p]x: dv = nu - [v]x phi, dp = rho - [p]x phi.
  const Vec3 v{ x[HEMERION_EKF_STATE_VELOCITY + 0],
                x[HEMERION_EKF_STATE_VELOCITY + 1],
                x[HEMERION_EKF_STATE_VELOCITY + 2] };
  const Vec3 p{ x[HEMERION_EKF_STATE_POSITION + 0],
                x[HEMERION_EKF_STATE_POSITION + 1],
                x[HEMERION_EKF_STATE_POSITION + 2] };
  etl::array<double, n * n> K{};
  for (std::size_t i = 0; i < n; ++i)
    K[i * n + i] = 1.0;
  const Mat3 sv = skew(v);
  const Mat3 sp = skew(p);
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t c = 0; c < 3; ++c)
    {
      K[(iNu + r) * n + iPhi + c] = -at(sv, r, c);
      K[(iRho + r) * n + iPhi + c] = -at(sp, r, c);
    }

  etl::array<double, n> out{};
  for (std::size_t i = 0; i < n; ++i)
  {
    double s = 0.0;
    for (std::size_t a = 0; a < n; ++a)
    {
      const double kia = K[i * n + a];
      if (kia == 0.0)
        continue;
      for (std::size_t b = 0; b < n; ++b)
        s += kia * P[a * n + b] * K[i * n + b];
    }
    out[i] = s;
  }
  return out;
}

HEMERION_FLIGHT_SAFE_END;

}  // namespace hemerion::gnc
