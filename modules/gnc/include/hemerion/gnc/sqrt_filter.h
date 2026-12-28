// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file sqrt_filter.h
/// @brief Fixed-size, double-precision invariant EKF with a square-root covariance (TODO-sensor-fusion.md, step 9).
///
/// The mathematics -- state propagation, transition matrix and process noise, measurement models, retraction -- is
/// Aetherion's, delivered as generated C (src/hemerion_ekf.c). This file is the hand-written skeleton around it: it
/// owns the numerical form of the covariance, which Aetherion's step 7b decided to be a square root: P = S S^T.
/// The error is left-invariant (body axes), and the covariance is reset after every applied update (Aetherion
/// ADR-0009).
///
///   predict   S+ = R^T from the QR of [Phi S, Lq]^T, with Qd = Lq Lq^T (pivoted Cholesky, Qd has rank < n).
///   update    R = Rc Rc^T is whitened out, then each scalar row is applied by Potter's square-root update,
///             S+ = S (I - gamma f f^T), f = S^T h, gamma = 1 / (|f|^2 + 1 + sqrt(|f|^2 + 1)).
///             Rows are chained in error-state space (innovation z_j - h_j delta), one retraction at the end, so the
///             result equals the batch update the reference filter makes.
///   GNSS      position and velocity are linearised a second time, at the estimate the first pass gives, before the
///             update is applied (Aetherion ADR-0010). The gate and the reported NIS use the first pass.
///   reset     S <- J(delta) S, with J the group Jacobian of the correction: the covariance then describes the error
///             about the corrected estimate.
///
/// No heap, no exceptions, no recursion. The generated functions are double precision and are called through small
/// double staging buffers (22 + 512 values at most); the state, the factor and all products in the skeleton
/// are double as well: in float32, rounding made the filter overconfident (doc/explanation/gnc_navigation.rst, "250 Hz
/// and float32"). Measurements come in as float, which is more than the sensors resolve.
/// Indices come from the generated header, never from literals.
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

#include <etl/array.h>

namespace hemerion::gnc
{

/// Dimensions of the one generated configuration this build was made with.
inline constexpr std::size_t kErrorDim = 19;
inline constexpr std::size_t kNoiseDim = 16;
inline constexpr std::size_t kStateDim = 25;
inline constexpr std::size_t kFrameDim = 12;

/// Hash of the configuration descriptor the generated code was made from (HEMERION_EKF_CONFIG_HASH).
[[nodiscard]] std::uint64_t compiledConfigurationHash();

/// The measurements the filter takes; also the index of a sensor's health counters.
enum class SensorId : std::uint8_t
{
  kGnssPosition,
  kGnssVelocity,
  kBarometer,
  kMagnetometer,
};
inline constexpr std::size_t kSensorCount = 4;

/// A gate limit that never trips: every finite NIS passes.
inline constexpr float kNoGate = std::numeric_limits<float>::infinity();

/// What the gate has done to one sensor's measurements. Part of the filter, so a snapshot restored by a rewind carries
/// the counts as they stood then.
struct SensorHealthCounters
{
  std::uint32_t consecutiveGated = 0;  ///< measurements gated since the last one applied
  std::uint32_t totalGated = 0;
};

struct UpdateResult
{
  bool applied = false;   ///< false: the measurement was refused and nothing changed
  bool rejected = false;  ///< true: non-finite input, or a non-positive innovation covariance
  bool gated = false;     ///< true: the innovation was too large for the gate; nothing changed. `nis` is set
  float nis = 0.0F;       ///< z^T S^-1 z of the whole measurement
};

class SquareRootFilter
{
public:
  using State = etl::array<double, kStateDim>;

  /// Frame: ECI position of the LCI origin, then R_WL row-major (kFrameDim values).
  /// qcDiag: diagonal of the continuous process-noise PSD (kNoiseDim values).
  /// P0Upper: upper triangle of the initial covariance, row by row (kErrorDim (kErrorDim + 1) / 2 values),
  /// in the convention's error coordinates. Returns false if P0 is not positive semi-definite.
  [[nodiscard]] bool initialise(const double* frame, const double* qcDiag, const State& x0, const double* P0Upper);

  /// One strapdown step and covariance prediction over dt.
  [[nodiscard]] bool predict(const float* gyro_rad_s, const float* accel_m_s2, float dt_s);

  /// y (3), meas_cov (3 x 3 row-major), both in LCI.
  ///
  /// `gateNis` is the innovation gate: a measurement whose whole-measurement NIS (z^T S^-1 z, the figure in
  /// UpdateResult::nis) exceeds it is not applied, and UpdateResult::gated is set. The test is made on the same figure
  /// the update would log, before anything is committed, so a gated measurement leaves the state and the factor
  /// untouched. kNoGate (the default) applies every valid measurement, as before.
  UpdateResult updateGnssPosition(const float* y, const float* measCov, float gateNis = kNoGate);
  UpdateResult updateGnssVelocity(const float* y, const float* measCov, float gateNis = kNoGate);
  /// Pressure altitude [m] and its sigma [m].
  UpdateResult updateBarometer(float y_m, float sigma_m, float gateNis = kNoGate);
  /// Magnetic field in body axes (3) [uT], the reference field in LCI at the estimate (3) [uT], and the noise sigma per
  /// axis [uT].
  UpdateResult
  updateMagnetometer(const float* yBody_ut, const double* refFieldLci_ut, float sigma_ut, float gateNis = kNoGate);

  /// How often the gate has stopped this sensor's measurements, since initialise().
  [[nodiscard]] const SensorHealthCounters& health(SensorId sensor) const
  {
    return health_[static_cast<std::size_t>(sensor)];
  }

  [[nodiscard]] const State& state() const { return x_; }
  /// P = S S^T, upper triangle row by row, in double (a diagnostic; not used by the filter).
  void covarianceUpper(double* out) const;
  /// The factor S, row-major kErrorDim x kErrorDim.
  [[nodiscard]] const etl::array<double, kErrorDim * kErrorDim>& factor() const { return S_; }

private:
  /// A generated GNSS measurement function: innovation, Jacobian and covariance at a state.
  using GnssFunction = void (*)(const double*, double*);

  /// predictedNis: the NIS to gate on and report instead of the one of z and H, for a relinearised update.
  UpdateResult update(SensorId sensor,
                      const double* z,
                      const double* H,
                      const double* R,
                      std::size_t m,
                      float gateNis,
                      const double* predictedNis = nullptr);

  UpdateResult updateGnss(SensorId sensor, GnssFunction linearise, const float* y, const float* measCov, float gateNis);
  /// The correction and the NIS of one linearisation of a 3-axis measurement. Changes nothing.
  bool firstCorrection(const double* z, const double* H, const double* R, double* delta, double& nis) const;
  /// z, H and R (in o) for the update about x_, linearised at x_ corrected by delta. False if not finite.
  bool relinearise(GnssFunction linearise, double* in, const double* delta, double* o) const;

  State x_{};
  etl::array<double, kErrorDim * kErrorDim> S_{};
  etl::array<double, kFrameDim> frame_{};
  etl::array<double, kNoiseDim> qcDiag_{};
  etl::array<SensorHealthCounters, kSensorCount> health_{};
};

}  // namespace hemerion::gnc
