// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file test_gnc_conversions.cpp
/// @brief The flight-side measurement preprocessing (geodesy.h, lci_frame.h) against Aetherion's own.
///
/// The expected values below were printed by Aetherion's code at eb787c2 -- LciFrame::FromGeodetic and
/// CodeGen::packFrame, MeasurementModels::gnssPositionLci / gnssVelocityLci / nedToLci, pressureAltitude_m,
/// Replay::truthToState, InvariantEKF<RI>::covarianceFromPhysical and continuousNoiseCovariance -- for the inputs
/// written beside them: the Kitty Hawk trim point of check-case 11 as the frame origin, a fix 12.34 s later. The
/// filter's reference and the flight code have to agree on these to the round-off of the arithmetic, or a correct
/// filter fed by this preprocessing would disagree with the replay that judges it.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <numbers>
#include <print>

#include "hemerion/gnc/geodesy.h"
#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/sqrt_filter.h"

namespace
{
using namespace hemerion::gnc;

constexpr double kDeg = std::numbers::pi / 180.0;
/// Failures so far (a function-local counter: no mutable global).
int& fails()
{
  static int count = 0;
  return count;
}

void near(double got, double want, double tol, const char* what, std::size_t index = 0)
{
  if (!(std::fabs(got - want) <= tol))
  {
    std::println(stderr, "FAIL: {}[{}] = {:.17g}, expected {:.17g} (tolerance {:.3g})", what, index, got, want, tol);
    ++fails();
  }
}

/// Relative to the larger of |want| and 1, so zeros are compared absolutely.
void close(double got, double want, double rel, const char* what, std::size_t index = 0)
{
  near(got, want, rel * std::fmax(1.0, std::fabs(want)), what, index);
}

LciFrame kittyHawk() { return LciFrame::fromGeodetic({ 36.019167 * kDeg, -75.674444 * kDeg, 10013.0 * 0.3048 }, 0.0); }

void testFrame()
{
  constexpr std::array<double, 12> want = { 1278530.701802064,
                                            -5006544.6944225021,
                                            3731706.7716646628,
                                            -0.1455033690927067,
                                            0.96890546448193238,
                                            -0.20012738563155838,
                                            0.56977053388309473,
                                            0.24743120437214647,
                                            0.78367042678764032,
                                            0.80882031892209827,
                                            0.0,
                                            -0.58805585763493184 };
  const auto got = kittyHawk().packed();
  for (std::size_t i = 0; i < 3; ++i)
    near(got[i], want[i], 1e-6, "frame origin", i);
  for (std::size_t i = 3; i < 12; ++i)
    near(got[i], want[i], 1e-14, "frame rotation", i);
}

void testGnss()
{
  const LciFrame frame = kittyHawk();
  constexpr double t = 12.34;
  near(frame.earthRotationAngle(t), 0.00089984699099999999, 1e-18, "era");

  const GeodeticPosition g{ 36.03 * kDeg, -75.66 * kDeg, 3060.0 };
  constexpr std::array<double, 3> pos = { 1204.6181452391552, 5951.5273897952429, -5.1513489154801846 };
  constexpr std::array<double, 3> vel = { 120.33026483689304, 486.6694585605145, -2.5238376553439252 };
  constexpr std::array<double, 9> C = { 0.99999975262659779,    0.00067740629567550337, -0.00018938704798321382,
                                        -0.0006775824441790923, 0.99999933651448669,    -0.00093158607646798286,
                                        0.0001887558600545125,  0.00093171417135726187, 0.99999954813986225 };
  const Vec3 p = frame.positionLci(g, t);
  const Vec3 v = frame.velocityLci(g, Vec3{ 120.0, 110.0, -3.0 }, t);
  const Mat3 c = frame.nedToLci(g, t);
  for (std::size_t i = 0; i < 3; ++i)
  {
    near(p[i], pos[i], 1e-6, "gnss position LCI", i);
    near(v[i], vel[i], 1e-9, "gnss velocity LCI", i);
  }
  for (std::size_t i = 0; i < 9; ++i)
    near(c[i], C[i], 1e-14, "NED -> LCI", i);

  // The measurement the filter gets: single precision, covariance C diag(sh^2, sh^2, sv^2) C^T.
  GnssReading fix;
  fix.position = g;
  fix.v_ned = { 120.0, 110.0, -3.0 };
  fix.hasVelocity = true;
  fix.horizontalSigma_m = 1.5;
  fix.verticalSigma_m = 3.0;
  fix.speedSigma_m_s = 0.2;
  const LciMeasurement mp = gnssPositionMeasurement(frame, fix, t);
  const LciMeasurement mv = gnssVelocityMeasurement(frame, fix, t);
  for (std::size_t i = 0; i < 3; ++i)
  {
    close(mp.y[i], pos[i], 1e-7, "position measurement", i);
    close(mv.y[i], vel[i], 1e-7, "velocity measurement", i);
  }
  const std::array<double, 3> d = { 1.5 * 1.5, 1.5 * 1.5, 3.0 * 3.0 };
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t col = 0; col < 3; ++col)
    {
      double s = 0.0;
      for (std::size_t k = 0; k < 3; ++k)
        s += C[3 * r + k] * d[k] * C[3 * col + k];
      close(mp.cov[3 * r + col], s, 1e-6, "position covariance", 3 * r + col);
      near(mv.cov[3 * r + col], r == col ? 0.04 : 0.0, 1e-8, "velocity covariance", 3 * r + col);
    }
}

void testPressureAltitude()
{
  constexpr std::array<std::array<double, 2>, 7> cases = { {
      { 120000.0, -1449.6472800805266 },
      { 101325.0, 0.0 },
      { 70000.0, 3013.6085179525417 },
      { 30000.0, 9177.1810530749426 },
      { 20000.0, 11805.943836039402 },
      { 5000.0, 20642.985774182602 },
      { 100.0, 48182.518412811878 },
  } };
  for (std::size_t i = 0; i < cases.size(); ++i)
    near(pressureAltitude_m(cases[i][0]), cases[i][1], 1e-8, "pressure altitude", i);
}

void testInitialState()
{
  const LciFrame frame = kittyHawk();
  GeodeticState g;
  g.position = { 36.0195 * kDeg, -75.6741 * kDeg, 3052.5 };
  g.v_ned = { 121.6, 121.7, 0.4 };
  g.yaw_rad = 45.0 * kDeg;
  g.pitch_rad = 2.656 * kDeg;
  g.roll_rad = 0.5 * kDeg;
  const SquareRootFilter::State x = stateFromGeodetic(frame, g, 0.25);
  constexpr std::array<double, 9> R = { 0.706357511119036,     -0.70678388537659687,  0.038930782906108748,
                                        0.70633801747291769,   0.70737569951599555,   0.026574890530050022,
                                        -0.046321394173200504, 0.0087269184835024674, 0.99888846691491706 };
  constexpr std::array<double, 3> v = { 121.60710179099566, 498.49610449005587, 0.4104778365142252 };
  constexpr std::array<double, 3> p = { 36.968099831358231, 125.22295559476032, -0.53626531837542046 };
  for (std::size_t i = 0; i < 9; ++i)
    near(x[i], R[i], 1e-7, "initial attitude", i);
  for (std::size_t i = 0; i < 3; ++i)
  {
    close(x[9 + i], v[i], 1e-7, "initial velocity", i);
    close(x[12 + i], p[i], 1e-7, "initial position", i);
  }
  for (std::size_t i = 15; i < kStateDim; ++i)
    near(x[i], 0.0, 0.0, "initial bias", i);

  // P0 in the left-invariant coordinates, phi, nu and rho in body axes: the default sigmas are the same on all three
  // axes, so R^T sigma^2 R leaves them as they are, and nothing couples through v or p.
  const auto P0 = initialCovarianceUpper(x, InitialSigma{});
  const std::array<double, 7> blockSigma = { InitialSigma{}.attitude_rad,   InitialSigma{}.velocity_m_s,
                                             InitialSigma{}.position_m,     InitialSigma{}.gyroBias_rad_s,
                                             InitialSigma{}.accelBias_m_s2, InitialSigma{}.baroBias_m,
                                             InitialSigma{}.magBias_ut };
  for (std::size_t i = 0, k = 0; i < kErrorDim; ++i)
    for (std::size_t j = i; j < kErrorDim; ++j, ++k)
    {
      const double s = i < 16 ? blockSigma[i / 3] : blockSigma[6];
      near(P0[k], i == j ? s * s : 0.0, 1e-12 * std::fmax(1.0, s * s), "P0 upper", k);
    }

  // And back: the physical variances are the sigmas P0 was built from.
  const InitialSigma sigma;
  const auto physical = physicalVariance(x, P0.data());
  const std::array<double, 6> blocks = { sigma.attitude_rad,   sigma.velocity_m_s,   sigma.position_m,
                                         sigma.gyroBias_rad_s, sigma.accelBias_m_s2, sigma.baroBias_m };
  for (std::size_t i = 0; i < kErrorDim; ++i)
  {
    const double s = i < 16 ? blocks[i / 3] : sigma.magBias_ut;
    close(physical[i], s * s, 1e-9, "physical variance", i);
  }

  // Different variances on the body axes tell R from R^T: var_L[r] = sum_c R(r, c)^2 var_B[c], for each block.
  std::array<double, kCovarianceUpperDim> body{};
  for (std::size_t i = 0, k = 0; i < kErrorDim; k += kErrorDim - i, ++i)
    body[k] = static_cast<double>(i + 1);
  const auto turned = physicalVariance(x, body.data());
  for (std::size_t i = 0; i < kErrorDim; ++i)
  {
    auto want = static_cast<double>(i + 1);
    if (i < 9)
    {
      const std::size_t row = i % 3;
      const std::size_t block = i - row;
      want = 0.0;
      for (std::size_t c = 0; c < 3; ++c)
        want += R[3 * row + c] * R[3 * row + c] * static_cast<double>(block + c + 1);
    }
    close(turned[i], want, 1e-6, "variance turned to LCI", i);
  }
}

void testMagneticField()
{
  // Away from the frame's origin, an hour after its epoch: R^T m_L must be the NED field turned into body axes.
  const LciFrame frame = LciFrame::fromGeodetic({ 36.019167 * kDeg, -75.674444 * kDeg, 3052.0 }, 0.0);
  GeodeticState g;
  g.position = { 37.2 * kDeg, -74.1 * kDeg, 9000.0 };
  g.yaw_rad = 130.0 * kDeg;
  g.pitch_rad = 12.0 * kDeg;
  g.roll_rad = -40.0 * kDeg;
  const Vec3 ned = { 21.0, -4.2, 43.5 };
  const double t = 3600.0;
  const SquareRootFilter::State x = stateFromGeodetic(frame, g, t);
  const Vec3 m_L = magneticFieldLci(frame, x, ned, t);
  Mat3 R_LB{};
  for (std::size_t i = 0; i < 9; ++i)
    R_LB[i] = x[i];
  const Vec3 got = multiplyTransposed(R_LB, m_L);
  const Vec3 want = multiplyTransposed(rotationNedFromBody(g.yaw_rad, g.pitch_rad, g.roll_rad), ned);
  for (std::size_t i = 0; i < 3; ++i)
    near(got[i], want[i], 1e-9, "magnetic field in body axes", i);
}

void testGeodeticReadout()
{
  // ECEF -> geodetic against the forward map, from the sea surface to orbit.
  for (const double h : { -100.0, 0.0, 3052.5, 30000.0, 400000.0 })
    for (const double lat : { -89.9, -36.0, 0.0, 36.019167, 89.9 })
    {
      const Vec3 g = ecefToGeodetic(geodeticToEcef(lat * kDeg, -75.674444 * kDeg, h));
      near(g[0], lat * kDeg, 1e-12, "ecef->geodetic latitude");
      near(g[1], -75.674444 * kDeg, 1e-12, "ecef->geodetic longitude");
      near(g[2], h, 1e-6, "ecef->geodetic height");
    }

  // geodeticFromState inverts stateFromGeodetic. A float32 state would miss these limits by orders of magnitude.
  const LciFrame frame = kittyHawk();
  GeodeticState g;
  g.position = { 36.0195 * kDeg, -75.6741 * kDeg, 3052.5 };
  g.v_ned = { 121.6, 121.7, 0.4 };
  g.yaw_rad = 45.0 * kDeg;
  g.pitch_rad = 2.656 * kDeg;
  g.roll_rad = -0.5 * kDeg;
  for (const double t : { 0.0, 0.25, 200.0 })
  {
    const GeodeticState back = geodeticFromState(frame, stateFromGeodetic(frame, g, t), t);
    near(back.position.lat_rad, g.position.lat_rad, 1e-13, "readout latitude");  // 1e-13 rad: 0.6 um
    near(back.position.lon_rad, g.position.lon_rad, 1e-13, "readout longitude");
    near(back.position.height_m, g.position.height_m, 1e-6, "readout height");
    for (std::size_t i = 0; i < 3; ++i)
      near(back.v_ned[i], g.v_ned[i], 1e-9, "readout velocity", i);
    near(back.yaw_rad, g.yaw_rad, 1e-12, "readout yaw");
    near(back.pitch_rad, g.pitch_rad, 1e-12, "readout pitch");
    near(back.roll_rad, g.roll_rad, 1e-12, "readout roll");
  }
}

}  // namespace

int main()
{
  testFrame();
  testGnss();
  testPressureAltitude();
  testInitialState();
  testGeodeticReadout();
  testMagneticField();
  std::println("{} failures", fails());
  return fails() == 0 ? 0 : 1;
}
