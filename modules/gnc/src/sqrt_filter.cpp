// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file sqrt_filter.cpp
/// @brief Implements hemerion::gnc::SquareRootFilter; see sqrt_filter.h for the algorithm.

#include "hemerion/gnc/sqrt_filter.h"

#include <cmath>

#include "FlightSafe.hpp"
#include "hemerion_ekf.h"

static_assert(HEMERION_EKF_ERROR_DIM == hemerion::gnc::kErrorDim, "generated error dimension differs from the skeleton's");
static_assert(HEMERION_EKF_NOISE_DIM == hemerion::gnc::kNoiseDim, "generated noise dimension differs from the skeleton's");
static_assert(HEMERION_EKF_STATE_DIM == hemerion::gnc::kStateDim, "generated state packing differs from the skeleton's");
static_assert(HEMERION_EKF_FRAME_DIM == hemerion::gnc::kFrameDim, "generated frame packing differs from the skeleton's");
static_assert(HEMERION_EKF_ERROR_CONVENTION_RIGHT_INVARIANT == 1, "the skeleton is generated for the right-invariant error");

namespace hemerion::gnc {

    HEMERION_FLIGHT_SAFE_BEGIN;

    namespace {
        constexpr std::size_t n = kErrorDim;

        /// Lower Cholesky of a symmetric positive-definite m x m matrix (row-major, double). False if not.
        bool choleskyLower(const double* A, std::size_t m, double* L)
        {
            for (std::size_t i = 0; i < m * m; ++i)
                L[i] = 0.0;
            for (std::size_t j = 0; j < m; ++j)
            {
                double d = A[j * m + j];
                for (std::size_t k = 0; k < j; ++k)
                    d -= L[j * m + k] * L[j * m + k];
                if (!(d > 0.0))
                    return false;
                const double ljj = std::sqrt(d);
                L[j * m + j] = ljj;
                for (std::size_t i = j + 1; i < m; ++i)
                {
                    double s = A[i * m + j];
                    for (std::size_t k = 0; k < j; ++k)
                        s -= L[i * m + k] * L[j * m + k];
                    L[i * m + j] = s / ljj;
                }
            }
            return true;
        }

        /// F with F F^T = A for a symmetric positive semi-definite m x m matrix (complete pivoting; columns after the
        /// numerical rank are zero). False if A has a clearly negative pivot or is not finite.
        bool factorPsd(const double* Ain, std::size_t m, double* F)
        {
            double a[n * n];
            double L[n * n];
            std::size_t perm[n];
            double maxDiag = 0.0;
            for (std::size_t i = 0; i < m; ++i)
            {
                perm[i] = i;
                maxDiag = std::fmax(maxDiag, std::fabs(Ain[i * m + i]));
                for (std::size_t j = 0; j < m; ++j)
                {
                    a[i * m + j] = 0.5 * (Ain[i * m + j] + Ain[j * m + i]);
                    if (!std::isfinite(a[i * m + j]))
                        return false;
                }
            }
            for (std::size_t i = 0; i < m * m; ++i)
                L[i] = 0.0;
            const double tol = 1e-13 * maxDiag;
            for (std::size_t k = 0; k < m; ++k)
            {
                std::size_t p = k;
                for (std::size_t i = k + 1; i < m; ++i)
                    if (a[i * m + i] > a[p * m + p])
                        p = i;
                if (a[p * m + p] < -1e-9 * maxDiag)
                    return false;
                if (a[p * m + p] <= tol)
                    break; // rank reached; the rest of the Schur complement is zero to rounding
                if (p != k)
                {
                    for (std::size_t j = 0; j < m; ++j)
                    { // swap rows then columns of a, rows of L, entries of perm
                        const double t = a[k * m + j];
                        a[k * m + j] = a[p * m + j];
                        a[p * m + j] = t;
                    }
                    for (std::size_t i = 0; i < m; ++i)
                    {
                        const double t = a[i * m + k];
                        a[i * m + k] = a[i * m + p];
                        a[i * m + p] = t;
                    }
                    for (std::size_t j = 0; j < k; ++j)
                    {
                        const double t = L[k * m + j];
                        L[k * m + j] = L[p * m + j];
                        L[p * m + j] = t;
                    }
                    const std::size_t t = perm[k];
                    perm[k] = perm[p];
                    perm[p] = t;
                }
                const double lkk = std::sqrt(a[k * m + k]);
                L[k * m + k] = lkk;
                for (std::size_t i = k + 1; i < m; ++i)
                    L[i * m + k] = a[i * m + k] / lkk;
                for (std::size_t i = k + 1; i < m; ++i)
                    for (std::size_t j = k + 1; j < m; ++j)
                        a[i * m + j] -= L[i * m + k] * L[j * m + k];
            }
            for (std::size_t i = 0; i < m; ++i)
                for (std::size_t j = 0; j < m; ++j)
                    F[perm[i] * m + j] = L[i * m + j];
            return true;
        }

        /// In-place Householder triangularisation of the rows x n matrix A (row-major, float): upper n x n triangle R.
        void householderQr(float* A, std::size_t rows)
        {
            for (std::size_t k = 0; k < n; ++k)
            {
                float norm2 = 0.0F;
                for (std::size_t i = k; i < rows; ++i)
                    norm2 += A[i * n + k] * A[i * n + k];
                if (!(norm2 > 0.0F))
                    continue;
                const float alpha = A[k * n + k] > 0.0F ? -std::sqrt(norm2) : std::sqrt(norm2);
                float v[2 * n];
                for (std::size_t i = k; i < rows; ++i)
                    v[i] = A[i * n + k];
                v[k] -= alpha;
                float vnorm2 = 0.0F;
                for (std::size_t i = k; i < rows; ++i)
                    vnorm2 += v[i] * v[i];
                if (!(vnorm2 > 0.0F))
                    continue;
                for (std::size_t j = k; j < n; ++j)
                {
                    float dot = 0.0F;
                    for (std::size_t i = k; i < rows; ++i)
                        dot += v[i] * A[i * n + j];
                    const float scale = 2.0F * dot / vnorm2;
                    for (std::size_t i = k; i < rows; ++i)
                        A[i * n + j] -= scale * v[i];
                }
            }
        }

        bool allFinite(const double* x, std::size_t count)
        {
            for (std::size_t i = 0; i < count; ++i)
                if (!std::isfinite(x[i]))
                    return false;
            return true;
        }
    } // namespace

    std::uint64_t compiledConfigurationHash() { return HEMERION_EKF_CONFIG_HASH; }

    bool SquareRootFilter::initialise(const double* frame, const double* qcDiag, const State& x0, const double* P0Upper)
    {
        for (std::size_t i = 0; i < kFrameDim; ++i)
            frame_[i] = frame[i];
        for (std::size_t i = 0; i < kNoiseDim; ++i)
            qcDiag_[i] = qcDiag[i];
        double P[n * n];
        std::size_t k = 0;
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = i; j < n; ++j, ++k)
                P[i * n + j] = P[j * n + i] = P0Upper[k];
        double F[n * n];
        if (!factorPsd(P, n, F))
            return false;
        for (std::size_t i = 0; i < n * n; ++i)
            S_[i] = static_cast<float>(F[i]);
        x_ = x0;
        return true;
    }

    bool SquareRootFilter::predict(const float* gyro, const float* accel, float dt)
    {
        double in[HEMERION_EKF_TRANSITION_N_IN];
        for (std::size_t i = 0; i < kStateDim; ++i)
            in[HEMERION_EKF_TRANSITION_IN_STATE + i] = static_cast<double>(x_[i]);
        for (std::size_t i = 0; i < 3; ++i)
        {
            in[HEMERION_EKF_TRANSITION_IN_GYRO + i] = static_cast<double>(gyro[i]);
            in[HEMERION_EKF_TRANSITION_IN_ACCEL + i] = static_cast<double>(accel[i]);
        }
        in[HEMERION_EKF_TRANSITION_IN_DT] = static_cast<double>(dt);
        for (std::size_t i = 0; i < kFrameDim; ++i)
            in[HEMERION_EKF_TRANSITION_IN_FRAME + i] = frame_[i];
        for (std::size_t i = 0; i < kNoiseDim; ++i)
            in[HEMERION_EKF_TRANSITION_IN_QC_DIAG + i] = qcDiag_[i];
        if (!allFinite(in, HEMERION_EKF_TRANSITION_N_IN))
            return false;

        // propagate takes the same leading inputs (state, gyro, accel, dt, frame)
        double nx[HEMERION_EKF_PROPAGATE_N_OUT];
        hemerion_ekf_propagate(in, nx);
        double tr[HEMERION_EKF_TRANSITION_N_OUT];
        hemerion_ekf_transition(in, tr);
        if (!allFinite(nx, kStateDim) || !allFinite(tr, HEMERION_EKF_TRANSITION_N_OUT))
            return false;

        double Lq[n * n];
        if (!factorPsd(tr + HEMERION_EKF_TRANSITION_OUT_QD, n, Lq))
            return false;

        // Pre-array [Phi S, Lq]^T, 2n x n, then QR: S+ = R^T.
        float A[2 * n * n];
        for (std::size_t c = 0; c < n; ++c)
        {
            for (std::size_t r = 0; r < n; ++r)
            {
                float s = 0.0F;
                for (std::size_t k = 0; k < n; ++k)
                    s += static_cast<float>(tr[HEMERION_EKF_TRANSITION_OUT_PHI + r * n + k]) * S_[k * n + c];
                A[c * n + r] = s;                                   // (Phi S)^T(c, r)
                A[(n + c) * n + r] = static_cast<float>(Lq[r * n + c]); // Lq^T(c, r)
            }
        }
        householderQr(A, 2 * n);
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j)
                S_[i * n + j] = 0.0F;
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = i; j < n; ++j)
                S_[j * n + i] = A[i * n + j]; // S+ = R^T
        for (std::size_t i = 0; i < kStateDim; ++i)
            x_[i] = static_cast<float>(nx[i]);
        return true;
    }

    UpdateResult SquareRootFilter::update(const double* z, const double* H, const double* R, std::size_t m)
    {
        UpdateResult out;
        out.rejected = true;
        if (!allFinite(z, m) || !allFinite(H, m * n) || !allFinite(R, m * m))
            return out;
        double Rc[9];
        if (!choleskyLower(R, m, Rc))
            return out;

        // Whiten: Rc w = z, Rc W = H (forward substitution), so every row has unit noise.
        double w[3];
        double W[3 * n];
        for (std::size_t i = 0; i < m; ++i)
        {
            double s = z[i];
            for (std::size_t k = 0; k < i; ++k)
                s -= Rc[i * m + k] * w[k];
            w[i] = s / Rc[i * m + i];
            for (std::size_t j = 0; j < n; ++j)
            {
                double t = H[i * n + j];
                for (std::size_t k = 0; k < i; ++k)
                    t -= Rc[i * m + k] * W[k * n + j];
                W[i * n + j] = t / Rc[i * m + i];
            }
        }

        float S[n * n];
        for (std::size_t i = 0; i < n * n; ++i)
            S[i] = S_[i];
        float delta[n] = {};
        float nis = 0.0F;
        for (std::size_t r = 0; r < m; ++r)
        {
            float h[n];
            float hd = 0.0F;
            for (std::size_t j = 0; j < n; ++j)
            {
                h[j] = static_cast<float>(W[r * n + j]);
                hd += h[j] * delta[j];
            }
            const float zr = static_cast<float>(w[r]) - hd; // innovation after the rows already applied
            float f[n];
            float alpha = 1.0F;
            for (std::size_t j = 0; j < n; ++j)
            {
                float s = 0.0F;
                for (std::size_t k = 0; k < n; ++k)
                    s += S[k * n + j] * h[k];
                f[j] = s;
                alpha += s * s;
            }
            if (!(alpha > 0.0F) || !std::isfinite(alpha))
                return out;
            float g[n];
            for (std::size_t i = 0; i < n; ++i)
            {
                float s = 0.0F;
                for (std::size_t k = 0; k < n; ++k)
                    s += S[i * n + k] * f[k];
                g[i] = s;
            }
            nis += zr * zr / alpha;
            const float gamma = 1.0F / (alpha + std::sqrt(alpha));
            for (std::size_t i = 0; i < n; ++i)
            {
                delta[i] += g[i] / alpha * zr;
                for (std::size_t j = 0; j < n; ++j)
                    S[i * n + j] -= gamma * g[i] * f[j];
            }
        }

        double rin[HEMERION_EKF_RETRACT_N_IN];
        for (std::size_t i = 0; i < kStateDim; ++i)
            rin[HEMERION_EKF_RETRACT_IN_STATE + i] = static_cast<double>(x_[i]);
        for (std::size_t i = 0; i < n; ++i)
            rin[HEMERION_EKF_RETRACT_IN_DELTA + i] = static_cast<double>(delta[i]);
        double rout[HEMERION_EKF_RETRACT_N_OUT];
        hemerion_ekf_retract(rin, rout);
        if (!allFinite(rout, kStateDim) || !std::isfinite(nis))
            return out;

        for (std::size_t i = 0; i < kStateDim; ++i)
            x_[i] = static_cast<float>(rout[i]);
        for (std::size_t i = 0; i < n * n; ++i)
            S_[i] = S[i];
        out.applied = true;
        out.rejected = false;
        out.nis = nis;
        return out;
    }

    UpdateResult SquareRootFilter::updateGnssPosition(const float* y, const float* measCov)
    {
        double in[HEMERION_EKF_GNSS_POSITION_N_IN];
        for (std::size_t i = 0; i < kStateDim; ++i)
            in[HEMERION_EKF_GNSS_POSITION_IN_STATE + i] = static_cast<double>(x_[i]);
        for (std::size_t i = 0; i < 3; ++i)
            in[HEMERION_EKF_GNSS_POSITION_IN_Y + i] = static_cast<double>(y[i]);
        for (std::size_t i = 0; i < 9; ++i)
            in[HEMERION_EKF_GNSS_POSITION_IN_MEAS_COV + i] = static_cast<double>(measCov[i]);
        double o[HEMERION_EKF_GNSS_POSITION_N_OUT];
        hemerion_ekf_gnss_position(in, o);
        return update(o + HEMERION_EKF_GNSS_POSITION_OUT_Z, o + HEMERION_EKF_GNSS_POSITION_OUT_H,
            o + HEMERION_EKF_GNSS_POSITION_OUT_R, 3);
    }

    UpdateResult SquareRootFilter::updateGnssVelocity(const float* y, const float* measCov)
    {
        double in[HEMERION_EKF_GNSS_VELOCITY_N_IN];
        for (std::size_t i = 0; i < kStateDim; ++i)
            in[HEMERION_EKF_GNSS_VELOCITY_IN_STATE + i] = static_cast<double>(x_[i]);
        for (std::size_t i = 0; i < 3; ++i)
            in[HEMERION_EKF_GNSS_VELOCITY_IN_Y + i] = static_cast<double>(y[i]);
        for (std::size_t i = 0; i < 9; ++i)
            in[HEMERION_EKF_GNSS_VELOCITY_IN_MEAS_COV + i] = static_cast<double>(measCov[i]);
        double o[HEMERION_EKF_GNSS_VELOCITY_N_OUT];
        hemerion_ekf_gnss_velocity(in, o);
        return update(o + HEMERION_EKF_GNSS_VELOCITY_OUT_Z, o + HEMERION_EKF_GNSS_VELOCITY_OUT_H,
            o + HEMERION_EKF_GNSS_VELOCITY_OUT_R, 3);
    }

    UpdateResult SquareRootFilter::updateBarometer(float y_m, float sigma_m)
    {
        double in[HEMERION_EKF_BAROMETER_N_IN];
        for (std::size_t i = 0; i < kStateDim; ++i)
            in[HEMERION_EKF_BAROMETER_IN_STATE + i] = static_cast<double>(x_[i]);
        in[HEMERION_EKF_BAROMETER_IN_Y] = static_cast<double>(y_m);
        in[HEMERION_EKF_BAROMETER_IN_MEAS_SIGMA] = static_cast<double>(sigma_m);
        for (std::size_t i = 0; i < kFrameDim; ++i)
            in[HEMERION_EKF_BAROMETER_IN_FRAME + i] = frame_[i];
        double o[HEMERION_EKF_BAROMETER_N_OUT];
        hemerion_ekf_barometer(in, o);
        return update(o + HEMERION_EKF_BAROMETER_OUT_Z, o + HEMERION_EKF_BAROMETER_OUT_H,
            o + HEMERION_EKF_BAROMETER_OUT_R, 1);
    }

    void SquareRootFilter::covarianceUpper(double* out) const
    {
        std::size_t k = 0;
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = i; j < n; ++j, ++k)
            {
                double s = 0.0;
                for (std::size_t c = 0; c < n; ++c)
                    s += static_cast<double>(S_[i * n + c]) * static_cast<double>(S_[j * n + c]);
                out[k] = s;
            }
    }

    HEMERION_FLIGHT_SAFE_END;

} // namespace hemerion::gnc
