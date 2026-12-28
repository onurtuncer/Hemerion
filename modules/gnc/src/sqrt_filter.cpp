// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file sqrt_filter.cpp
/// @brief Implements hemerion::gnc::SquareRootFilter; see sqrt_filter.h for the algorithm.

#include "hemerion/gnc/sqrt_filter.h"

#include <cmath>

#include <etl/array.h>

#include "FlightSafe.hpp"
#include "hemerion_ekf.h"

static_assert(HEMERION_EKF_ERROR_DIM == hemerion::gnc::kErrorDim,
              "generated error dimension differs from the skeleton's");
static_assert(HEMERION_EKF_NOISE_DIM == hemerion::gnc::kNoiseDim,
              "generated noise dimension differs from the skeleton's");
static_assert(HEMERION_EKF_STATE_DIM == hemerion::gnc::kStateDim,
              "generated state packing differs from the skeleton's");
static_assert(HEMERION_EKF_FRAME_DIM == hemerion::gnc::kFrameDim,
              "generated frame packing differs from the skeleton's");
static_assert(HEMERION_EKF_ERROR_CONVENTION_RIGHT_INVARIANT == 0,
              "lci_frame.cpp maps physical sigmas to the left-invariant error");
static_assert(HEMERION_EKF_COVARIANCE_RESET == 1, "update() applies the covariance reset");
static_assert(HEMERION_EKF_GNSS_UPDATE_RELINEARISED == 1, "updateGnss() linearises a GNSS update twice");
// updateGnss() serves both GNSS functions through one layout.
static_assert(HEMERION_EKF_GNSS_POSITION_N_IN == HEMERION_EKF_GNSS_VELOCITY_N_IN, "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_N_OUT == HEMERION_EKF_GNSS_VELOCITY_N_OUT, "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_IN_STATE == HEMERION_EKF_GNSS_VELOCITY_IN_STATE,
              "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_IN_Y == HEMERION_EKF_GNSS_VELOCITY_IN_Y, "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_IN_MEAS_COV == HEMERION_EKF_GNSS_VELOCITY_IN_MEAS_COV,
              "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_OUT_Z == HEMERION_EKF_GNSS_VELOCITY_OUT_Z, "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_OUT_H == HEMERION_EKF_GNSS_VELOCITY_OUT_H, "the two GNSS functions differ");
static_assert(HEMERION_EKF_GNSS_POSITION_OUT_R == HEMERION_EKF_GNSS_VELOCITY_OUT_R, "the two GNSS functions differ");

namespace hemerion::gnc
{

HEMERION_FLIGHT_SAFE_BEGIN;

namespace
{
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
  etl::array<double, n * n> a{};
  etl::array<double, n * n> L{};
  etl::array<std::size_t, n> perm{};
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
      break;  // rank reached; the rest of the Schur complement is zero to rounding
    if (p != k)
    {
      for (std::size_t j = 0; j < m; ++j)
      {  // swap rows then columns of a, rows of L, entries of perm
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

/// In-place Householder triangularisation of the rows x n matrix A (row-major, double): upper n x n triangle R.
/// Rows with a zero in the pivot column are left out of its reflection: their terms are exact zeros, so the result is
/// the same to the last bit. In the time update that is about half of the rows, because the bias blocks do not couple.
void householderQr(double* A, std::size_t rows)
{
  for (std::size_t k = 0; k < n; ++k)
  {
    double norm2 = 0.0;
    for (std::size_t i = k; i < rows; ++i)
      norm2 += A[i * n + k] * A[i * n + k];
    if (!(norm2 > 0.0))
      continue;
    const double alpha = A[k * n + k] > 0.0 ? -std::sqrt(norm2) : std::sqrt(norm2);
    etl::array<double, 2 * n> v{};
    etl::array<std::size_t, 2 * n> row{};
    std::size_t m = 0;
    for (std::size_t i = k; i < rows; ++i)
    {
      const double a = i == k ? A[i * n + k] - alpha : A[i * n + k];
      if (a == 0.0)
        continue;
      v[m] = a;
      row[m++] = i * n;
    }
    double vnorm2 = 0.0;
    for (std::size_t i = 0; i < m; ++i)
      vnorm2 += v[i] * v[i];
    if (!(vnorm2 > 0.0))
      continue;
    for (std::size_t j = k; j < n; ++j)
    {
      double dot = 0.0;
      for (std::size_t i = 0; i < m; ++i)
        dot += v[i] * A[row[i] + j];
      const double scale = 2.0 * dot / vnorm2;
      for (std::size_t i = 0; i < m; ++i)
        A[row[i] + j] -= scale * v[i];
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
}  // namespace

std::uint64_t compiledConfigurationHash() { return HEMERION_EKF_CONFIG_HASH; }

bool SquareRootFilter::initialise(const double* frame, const double* qcDiag, const State& x0, const double* P0Upper)
{
  for (std::size_t i = 0; i < kFrameDim; ++i)
    frame_[i] = frame[i];
  for (std::size_t i = 0; i < kNoiseDim; ++i)
    qcDiag_[i] = qcDiag[i];
  health_ = {};
  etl::array<double, n * n> P{};
  std::size_t k = 0;
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = i; j < n; ++j, ++k)
      P[i * n + j] = P[j * n + i] = P0Upper[k];
  etl::array<double, n * n> F{};
  if (!factorPsd(P.data(), n, F.data()))
    return false;
  for (std::size_t i = 0; i < n * n; ++i)
    S_[i] = F[i];
  x_ = x0;
  return true;
}

bool SquareRootFilter::predict(const float* gyro, const float* accel, float dt)
{
  etl::array<double, HEMERION_EKF_TRANSITION_N_IN> in{};
  for (std::size_t i = 0; i < kStateDim; ++i)
    in[HEMERION_EKF_TRANSITION_IN_STATE + i] = x_[i];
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
  if (!allFinite(in.data(), HEMERION_EKF_TRANSITION_N_IN))
    return false;

  // propagate takes the same leading inputs (state, gyro, accel, dt, frame)
  etl::array<double, HEMERION_EKF_PROPAGATE_N_OUT> nx{};
  hemerion_ekf_propagate(in.data(), nx.data());
  etl::array<double, HEMERION_EKF_TRANSITION_N_OUT> tr{};
  hemerion_ekf_transition(in.data(), tr.data());
  if (!allFinite(nx.data(), kStateDim) || !allFinite(tr.data(), HEMERION_EKF_TRANSITION_N_OUT))
    return false;

  etl::array<double, n * n> Lq{};
  if (!factorPsd(tr.data() + HEMERION_EKF_TRANSITION_OUT_QD, n, Lq.data()))
    return false;

  // Pre-array [Phi S, Lq]^T, 2n x n, then QR: S+ = R^T.
  etl::array<double, 2 * n * n> A{};
  for (std::size_t r = 0; r < n; ++r)
  {
    // The bias rows of Phi are those of the identity, and its navigation rows are half zeros: skip them.
    for (std::size_t k = 0; k < n; ++k)
    {
      const double phi = tr[HEMERION_EKF_TRANSITION_OUT_PHI + r * n + k];
      if (phi == 0.0)
        continue;
      for (std::size_t c = 0; c < n; ++c)
        A[c * n + r] += phi * S_[k * n + c];  // (Phi S)^T(c, r)
    }
    for (std::size_t c = 0; c < n; ++c)
      A[(n + c) * n + r] = Lq[r * n + c];  // Lq^T(c, r)
  }
  householderQr(A.data(), 2 * n);
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = 0; j < n; ++j)
      S_[i * n + j] = 0.0;
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = i; j < n; ++j)
      S_[j * n + i] = A[i * n + j];  // S+ = R^T
  for (std::size_t i = 0; i < kStateDim; ++i)
    x_[i] = nx[i];
  return true;
}

UpdateResult SquareRootFilter::update(SensorId sensor,
                                      const double* z,
                                      const double* H,
                                      const double* R,
                                      std::size_t m,
                                      float gateNis,
                                      const double* predictedNis)
{
  UpdateResult out;
  out.rejected = true;
  if (!allFinite(z, m) || !allFinite(H, m * n) || !allFinite(R, m * m))
    return out;
  etl::array<double, 9> Rc{};
  if (!choleskyLower(R, m, Rc.data()))
    return out;

  // Whiten: Rc w = z, Rc W = H (forward substitution), so every row has unit noise.
  etl::array<double, 3> w{};
  etl::array<double, 3 * n> W{};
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

  etl::array<double, n * n> S{};
  for (std::size_t i = 0; i < n * n; ++i)
    S[i] = S_[i];
  etl::array<double, n> delta{};
  double nis = 0.0;
  for (std::size_t r = 0; r < m; ++r)
  {
    etl::array<double, n> h{};
    double hd = 0.0;
    for (std::size_t j = 0; j < n; ++j)
    {
      h[j] = W[r * n + j];
      hd += h[j] * delta[j];
    }
    const double zr = w[r] - hd;  // innovation after the rows already applied
    etl::array<double, n> f{};
    double alpha = 1.0;
    for (std::size_t j = 0; j < n; ++j)
    {
      double s = 0.0;
      for (std::size_t k = 0; k < n; ++k)
        s += S[k * n + j] * h[k];
      f[j] = s;
      alpha += s * s;
    }
    if (!(alpha > 0.0) || !std::isfinite(alpha))
      return out;
    etl::array<double, n> g{};
    for (std::size_t i = 0; i < n; ++i)
    {
      double s = 0.0;
      for (std::size_t k = 0; k < n; ++k)
        s += S[i * n + k] * f[k];
      g[i] = s;
    }
    nis += zr * zr / alpha;
    const double gamma = 1.0 / (alpha + std::sqrt(alpha));
    for (std::size_t i = 0; i < n; ++i)
    {
      delta[i] += g[i] / alpha * zr;
      for (std::size_t j = 0; j < n; ++j)
        S[i * n + j] -= gamma * g[i] * f[j];
    }
  }

  if (predictedNis != nullptr)
    nis = *predictedNis;

  // The gate. `nis` is the whole-measurement z^T S^-1 z, finished before anything is committed (S and delta are local
  // copies), so a gated measurement leaves x_ and S_ as they were. A non-finite nis is not a gate case: it falls
  // through to the refusal below.
  SensorHealthCounters& counters = health_[static_cast<std::size_t>(sensor)];
  if (std::isfinite(nis) && nis > gateNis)
  {
    out.rejected = false;
    out.gated = true;
    out.nis = static_cast<float>(nis);
    ++counters.consecutiveGated;
    ++counters.totalGated;
    return out;
  }

  etl::array<double, HEMERION_EKF_RETRACT_N_IN> rin{};
  for (std::size_t i = 0; i < kStateDim; ++i)
    rin[HEMERION_EKF_RETRACT_IN_STATE + i] = x_[i];
  for (std::size_t i = 0; i < n; ++i)
    rin[HEMERION_EKF_RETRACT_IN_DELTA + i] = delta[i];
  etl::array<double, HEMERION_EKF_RETRACT_N_OUT> rout{};
  hemerion_ekf_retract(rin.data(), rout.data());
  if (!allFinite(rout.data(), kStateDim) || !std::isfinite(nis))
    return out;

  // The covariance reset: S describes the error about the estimate before the correction. S <- J S re-expresses it
  // about the corrected one. J is the identity outside the navigation block; its zeros are skipped.
  etl::array<double, HEMERION_EKF_COVARIANCE_RESET_N_OUT> reset{};
  hemerion_ekf_covariance_reset(delta.data(), reset.data());
  if (!allFinite(reset.data(), HEMERION_EKF_COVARIANCE_RESET_N_OUT))
    return out;
  etl::array<double, n * n> resetS{};
  for (std::size_t r = 0; r < n; ++r)
    for (std::size_t k = 0; k < n; ++k)
    {
      const double j = reset[HEMERION_EKF_COVARIANCE_RESET_OUT_J + r * n + k];
      if (j == 0.0)
        continue;
      for (std::size_t c = 0; c < n; ++c)
        resetS[r * n + c] += j * S[k * n + c];
    }

  for (std::size_t i = 0; i < kStateDim; ++i)
    x_[i] = rout[i];
  for (std::size_t i = 0; i < n * n; ++i)
    S_[i] = resetS[i];
  out.applied = true;
  out.rejected = false;
  out.nis = static_cast<float>(nis);
  counters.consecutiveGated = 0;
  return out;
}

bool SquareRootFilter::firstCorrection(const double* z,
                                       const double* H,
                                       const double* R,
                                       double* delta,
                                       double& nis) const
{
  // HS = H S and V = HS HS^T + R = L L^T; delta = S HS^T V^-1 z.
  etl::array<double, 3 * n> HS{};
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t k = 0; k < n; ++k)
    {
      const double h = H[i * n + k];
      if (h == 0.0)
        continue;
      for (std::size_t c = 0; c < n; ++c)
        HS[i * n + c] += h * S_[k * n + c];
    }
  etl::array<double, 9> V{};
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j)
    {
      double s = R[i * 3 + j];
      for (std::size_t c = 0; c < n; ++c)
        s += HS[i * n + c] * HS[j * n + c];
      V[i * 3 + j] = s;
    }
  etl::array<double, 9> L{};
  if (!choleskyLower(V.data(), 3, L.data()))
    return false;
  etl::array<double, 3> w{};
  nis = 0.0;
  for (std::size_t i = 0; i < 3; ++i)
  {
    double s = z[i];
    for (std::size_t k = 0; k < i; ++k)
      s -= L[i * 3 + k] * w[k];
    w[i] = s / L[i * 3 + i];
    nis += w[i] * w[i];
  }
  for (std::size_t r = 3; r > 0; --r)
  {
    const std::size_t i = r - 1;
    double s = w[i];
    for (std::size_t k = r; k < 3; ++k)
      s -= L[k * 3 + i] * w[k];
    w[i] = s / L[i * 3 + i];
  }
  etl::array<double, n> g{};
  for (std::size_t c = 0; c < n; ++c)
    for (std::size_t i = 0; i < 3; ++i)
      g[c] += HS[i * n + c] * w[i];
  for (std::size_t i = 0; i < n; ++i)
  {
    double s = 0.0;
    for (std::size_t c = 0; c < n; ++c)
      s += S_[i * n + c] * g[c];
    delta[i] = s;
  }
  return std::isfinite(nis) && allFinite(delta, n);
}

bool SquareRootFilter::relinearise(GnssFunction linearise, double* in, const double* delta, double* o) const
{
  constexpr std::size_t oz = HEMERION_EKF_GNSS_POSITION_OUT_Z;
  constexpr std::size_t oh = HEMERION_EKF_GNSS_POSITION_OUT_H;

  // The measurement at the estimate the first correction gives.
  etl::array<double, HEMERION_EKF_RETRACT_N_IN> rin{};
  for (std::size_t i = 0; i < kStateDim; ++i)
    rin[HEMERION_EKF_RETRACT_IN_STATE + i] = x_[i];
  for (std::size_t i = 0; i < n; ++i)
    rin[HEMERION_EKF_RETRACT_IN_DELTA + i] = delta[i];
  hemerion_ekf_retract(rin.data(), in + HEMERION_EKF_GNSS_POSITION_IN_STATE);
  linearise(in, o);

  // As an update about x_: H <- H J, z <- z + H delta, J being the reset Jacobian at delta.
  etl::array<double, HEMERION_EKF_COVARIANCE_RESET_N_OUT> J{};
  hemerion_ekf_covariance_reset(delta, J.data());
  for (std::size_t r = 0; r < 3; ++r)
  {
    etl::array<double, n> h{};
    for (std::size_t k = 0; k < n; ++k)
    {
      const double a = o[oh + r * n + k];
      if (a == 0.0)
        continue;
      for (std::size_t c = 0; c < n; ++c)
        h[c] += a * J[HEMERION_EKF_COVARIANCE_RESET_OUT_J + k * n + c];
    }
    for (std::size_t c = 0; c < n; ++c)
    {
      o[oh + r * n + c] = h[c];
      o[oz + r] += h[c] * delta[c];
    }
  }
  return allFinite(o, HEMERION_EKF_GNSS_POSITION_N_OUT);
}

UpdateResult SquareRootFilter::updateGnss(SensorId sensor,
                                          GnssFunction linearise,
                                          const float* y,
                                          const float* measCov,
                                          float gateNis)
{
  UpdateResult refused;
  refused.rejected = true;
  etl::array<double, HEMERION_EKF_GNSS_POSITION_N_IN> in{};
  for (std::size_t i = 0; i < kStateDim; ++i)
    in[HEMERION_EKF_GNSS_POSITION_IN_STATE + i] = x_[i];
  for (std::size_t i = 0; i < 3; ++i)
    in[HEMERION_EKF_GNSS_POSITION_IN_Y + i] = static_cast<double>(y[i]);
  for (std::size_t i = 0; i < 9; ++i)
    in[HEMERION_EKF_GNSS_POSITION_IN_MEAS_COV + i] = static_cast<double>(measCov[i]);
  etl::array<double, HEMERION_EKF_GNSS_POSITION_N_OUT> o{};
  linearise(in.data(), o.data());
  if (!allFinite(o.data(), HEMERION_EKF_GNSS_POSITION_N_OUT))
    return refused;

  etl::array<double, n> delta{};
  double nis = 0.0;
  if (!firstCorrection(o.data() + HEMERION_EKF_GNSS_POSITION_OUT_Z,
                       o.data() + HEMERION_EKF_GNSS_POSITION_OUT_H,
                       o.data() + HEMERION_EKF_GNSS_POSITION_OUT_R,
                       delta.data(),
                       nis))
    return refused;
  // A measurement the gate will stop needs no second pass; update() stops and counts it.
  if (!(nis > gateNis) && !relinearise(linearise, in.data(), delta.data(), o.data()))
    return refused;
  return update(sensor,
                o.data() + HEMERION_EKF_GNSS_POSITION_OUT_Z,
                o.data() + HEMERION_EKF_GNSS_POSITION_OUT_H,
                o.data() + HEMERION_EKF_GNSS_POSITION_OUT_R,
                3,
                gateNis,
                &nis);
}

UpdateResult SquareRootFilter::updateGnssPosition(const float* y, const float* measCov, float gateNis)
{
  return updateGnss(SensorId::kGnssPosition, &hemerion_ekf_gnss_position, y, measCov, gateNis);
}

UpdateResult SquareRootFilter::updateGnssVelocity(const float* y, const float* measCov, float gateNis)
{
  return updateGnss(SensorId::kGnssVelocity, &hemerion_ekf_gnss_velocity, y, measCov, gateNis);
}

UpdateResult SquareRootFilter::updateBarometer(float y_m, float sigma_m, float gateNis)
{
  etl::array<double, HEMERION_EKF_BAROMETER_N_IN> in{};
  for (std::size_t i = 0; i < kStateDim; ++i)
    in[HEMERION_EKF_BAROMETER_IN_STATE + i] = x_[i];
  in[HEMERION_EKF_BAROMETER_IN_Y] = static_cast<double>(y_m);
  in[HEMERION_EKF_BAROMETER_IN_MEAS_SIGMA] = static_cast<double>(sigma_m);
  for (std::size_t i = 0; i < kFrameDim; ++i)
    in[HEMERION_EKF_BAROMETER_IN_FRAME + i] = frame_[i];
  etl::array<double, HEMERION_EKF_BAROMETER_N_OUT> o{};
  hemerion_ekf_barometer(in.data(), o.data());
  return update(SensorId::kBarometer,
                o.data() + HEMERION_EKF_BAROMETER_OUT_Z,
                o.data() + HEMERION_EKF_BAROMETER_OUT_H,
                o.data() + HEMERION_EKF_BAROMETER_OUT_R,
                1,
                gateNis);
}

UpdateResult
SquareRootFilter::updateMagnetometer(const float* yBody_ut, const double* refFieldLci_ut, float sigma_ut, float gateNis)
{
  etl::array<double, HEMERION_EKF_MAGNETOMETER_N_IN> in{};
  for (std::size_t i = 0; i < kStateDim; ++i)
    in[HEMERION_EKF_MAGNETOMETER_IN_STATE + i] = x_[i];
  for (std::size_t i = 0; i < 3; ++i)
  {
    in[HEMERION_EKF_MAGNETOMETER_IN_Y + i] = static_cast<double>(yBody_ut[i]);
    in[HEMERION_EKF_MAGNETOMETER_IN_REF_FIELD + i] = refFieldLci_ut[i];
  }
  in[HEMERION_EKF_MAGNETOMETER_IN_MEAS_SIGMA] = static_cast<double>(sigma_ut);
  etl::array<double, HEMERION_EKF_MAGNETOMETER_N_OUT> o{};
  hemerion_ekf_magnetometer(in.data(), o.data());
  return update(SensorId::kMagnetometer,
                o.data() + HEMERION_EKF_MAGNETOMETER_OUT_Z,
                o.data() + HEMERION_EKF_MAGNETOMETER_OUT_H,
                o.data() + HEMERION_EKF_MAGNETOMETER_OUT_R,
                3,
                gateNis);
}

void SquareRootFilter::covarianceUpper(double* out) const
{
  std::size_t k = 0;
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = i; j < n; ++j, ++k)
    {
      double s = 0.0;
      for (std::size_t c = 0; c < n; ++c)
        s += S_[i * n + c] * S_[j * n + c];
      out[k] = s;
    }
}

HEMERION_FLIGHT_SAFE_END;

}  // namespace hemerion::gnc
