// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file sqrt_filter.h
/// @brief Fixed-size, single-precision invariant EKF with a square-root covariance (TODO-sensor-fusion.md, step 9).
///
/// The mathematics -- state propagation, transition matrix and process noise, measurement models, retraction -- is
/// Aetherion's, delivered as generated C (src/hemerion_ekf.c). This file is the hand-written skeleton around it: it owns
/// the numerical form of the covariance, which Aetherion's step 7b decided to be a square root: P = S S^T, S kept in
/// float32. Right-invariant error with a Joseph-form float32 covariance loses positive definiteness; with the factor
/// it does not (Aetherion doc/sensor_fusion.rst, "Follow-up: square-root covariance and a rocket ascent").
///
///   predict   S+ = R^T from the QR of [Phi S, Lq]^T, with Qd = Lq Lq^T (pivoted Cholesky, Qd has rank < n).
///   update    R = Rc Rc^T is whitened out, then each scalar row is applied by Potter's square-root update,
///             S+ = S (I - gamma f f^T), f = S^T h, gamma = 1 / (|f|^2 + 1 + sqrt(|f|^2 + 1)).
///             Rows are chained in error-state space (innovation z_j - h_j delta), one retraction at the end, so the
///             result equals the batch update the reference filter makes.
///
/// No heap, no exceptions, no recursion. The generated functions are double precision and are called through small
/// double staging buffers (22 + 512 values at most); the state, the factor and all products in the skeleton are float.
/// Indices come from the generated header, never from literals.
#pragma once

#include <cstddef>
#include <cstdint>

#include <etl/array.h>

namespace hemerion::gnc {

    /// Dimensions of the one generated configuration this build was made with.
    inline constexpr std::size_t kErrorDim = 16;
    inline constexpr std::size_t kNoiseDim = 13;
    inline constexpr std::size_t kStateDim = 22;
    inline constexpr std::size_t kFrameDim = 12;

    /// Hash of the configuration descriptor the generated code was made from (HEMERION_EKF_CONFIG_HASH).
    [[nodiscard]] std::uint64_t compiledConfigurationHash();

    struct UpdateResult
    {
        bool applied = false;  ///< false: the measurement was refused and nothing changed
        bool rejected = false; ///< true: non-finite input, or a non-positive innovation covariance
        float nis = 0.0F;      ///< z^T S^-1 z of the whole measurement
    };

    class SquareRootFilter
    {
    public:
        using State = etl::array<float, kStateDim>;

        /// Frame: ECI position of the LCI origin, then R_WL row-major (kFrameDim values).
        /// qcDiag: diagonal of the continuous process-noise PSD (kNoiseDim values).
        /// P0Upper: upper triangle of the initial covariance, row by row (kErrorDim (kErrorDim + 1) / 2 values),
        /// in the convention's error coordinates. Returns false if P0 is not positive semi-definite.
        [[nodiscard]] bool initialise(const double* frame, const double* qcDiag, const State& x0, const double* P0Upper);

        /// One strapdown step and covariance prediction over dt.
        [[nodiscard]] bool predict(const float* gyro_rad_s, const float* accel_m_s2, float dt_s);

        /// y (3), meas_cov (3 x 3 row-major), both in LCI.
        UpdateResult updateGnssPosition(const float* y, const float* measCov);
        UpdateResult updateGnssVelocity(const float* y, const float* measCov);
        /// Pressure altitude [m] and its sigma [m].
        UpdateResult updateBarometer(float y_m, float sigma_m);

        [[nodiscard]] const State& state() const { return x_; }
        /// P = S S^T, upper triangle row by row, in double (a diagnostic; not used by the filter).
        void covarianceUpper(double* out) const;
        /// The factor S, row-major kErrorDim x kErrorDim.
        [[nodiscard]] const etl::array<float, kErrorDim * kErrorDim>& factor() const { return S_; }

    private:
        UpdateResult update(const double* z, const double* H, const double* R, std::size_t m);

        State x_{};
        etl::array<float, kErrorDim * kErrorDim> S_{};
        etl::array<double, kFrameDim> frame_{};
        etl::array<double, kNoiseDim> qcDiag_{};
    };

} // namespace hemerion::gnc
