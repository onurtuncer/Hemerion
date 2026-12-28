// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file test_replay_equivalence.cpp
/// @brief Replay equivalence (TODO-sensor-fusion.md, step 9): the square-root filter, fed the inputs of
///        Aetherion's golden vectors, must reproduce the recorded outputs of the double-precision reference filter
///        within the tolerances below. The test refuses to run if the hash in the golden file differs
///        from the hash compiled into the module, and checks the banner of the generated code.
///
/// Comparison rule (Aetherion doc/codegen.rst): a deviation d passes if d <= abs + rel * r, with d and r the largest
/// absolute deviation and reference entry of a state block, of the innovation or of the NIS; for the covariance,
/// entry by entry with r = sqrt(P_ii P_jj) of the reference. The golden file states float64 tolerances;
/// Hemerion's are set here (see kTol).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <print>
#include <sstream>
#include <string>
#include <vector>

#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/sqrt_filter.h"

using hemerion::gnc::kCovarianceUpperDim;
using hemerion::gnc::kErrorDim;
using hemerion::gnc::kNoiseDim;
using hemerion::gnc::kStateDim;
using hemerion::gnc::SquareRootFilter;

namespace
{
struct Record
{
  std::string kind;
  std::vector<double> input, state, covariance, z;
  double nis = 0.0;
};

struct Golden
{
  std::uint64_t hash = 0;
  std::vector<double> frame, qc, state0, cov0;
  std::vector<Record> records;
};

std::vector<double> numbers(const std::vector<std::string>& f, std::size_t from, std::size_t count)
{
  std::vector<double> v;
  for (std::size_t i = 0; i < count; ++i)
    v.push_back(std::strtod(f.at(from + i).c_str(), nullptr));
  return v;
}

bool load(const std::string& path, Golden& g)
{
  std::ifstream is(path);
  if (!is)
    return false;
  std::string line;
  Record* open = nullptr;
  while (std::getline(is, line))
  {
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    if (line.empty() || line.front() == '#')
      continue;
    std::vector<std::string> f;
    std::stringstream ss(line);
    for (std::string t; std::getline(ss, t, ',');)
      f.push_back(t);
    const std::string& tag = f.front();
    if (tag == "hash")
      g.hash = std::strtoull(f.at(1).c_str(), nullptr, 16);
    else if (tag == "frame")
      g.frame = numbers(f, 1, 12);
    else if (tag == "qc_diag")
      g.qc = numbers(f, 1, kNoiseDim);
    else if (tag == "initial")
    {
      g.state0 = numbers(f, 1, kStateDim);
      g.cov0 = numbers(f, 1 + kStateDim, kCovarianceUpperDim);
    }
    else if (tag == "predict" || tag == "gnss_position" || tag == "gnss_velocity" || tag == "barometer" ||
             tag == "magnetometer")
    {
      Record r;
      r.kind = tag;
      std::size_t inputs = 12;  // gnss_position, gnss_velocity: y (3) and meas_cov (9)
      if (tag == "predict" || tag == "magnetometer")
        inputs = 7;
      else if (tag == "barometer")
        inputs = 2;
      r.input = numbers(f, 1, inputs);
      g.records.push_back(r);
      open = &g.records.back();
    }
    else if (tag == "innovation" && open != nullptr)
    {
      open->nis = std::strtod(f.at(1).c_str(), nullptr);
      open->z = numbers(f, 2, open->kind == "barometer" ? 1 : 3);
    }
    else if (tag == "state" && open != nullptr)
    {
      open->state = numbers(f, 1, kStateDim);
      open->covariance = numbers(f, 1 + kStateDim, kCovarianceUpperDim);
      open = nullptr;
    }
  }
  return !g.records.empty() && open == nullptr;
}

struct Tol
{
  const char* name;
  double abs, rel;
};

// Hemerion's tolerances, tighter than the filter needs: about 5x the worst deviations of the 1 s golden run (printed
// below). The skeleton computes and stores in double; what is left comes from its float32 measurement inputs. A state
// or a covariance factor kept in float32 fails them, which is the point: that rounding made the filter overconfident
// (doc/explanation/gnc_navigation.rst, "250 Hz and float32").
constexpr std::array<Tol, 10> kTol = { {
    { "attitude", 4e-6, 0 },
    { "velocity", 2e-5, 0 },
    { "position", 2e-4, 0 },
    { "gyro_bias", 6e-8, 0 },
    { "accel_bias", 7e-7, 0 },
    { "baro_bias", 7e-5, 0 },
    { "covariance", 1e-6, 1e-5 },
    { "innovation", 1e-3, 1e-5 },
    { "nis", 1e-3, 0 },
    { "mag_bias", 1.2e-4, 0 },
} };

struct Worst
{
  double ratio = 0.0, d = 0.0, r = 0.0;
  int record = -1;
};

// Deviation against the reference filter's own 1-sigma (from its covariance diagonal): the criterion that stays
// meaningful over a long replay, where the two may drift apart by a fraction of the uncertainty.
struct Sigma
{
  std::array<double, 6> worst{};  ///< v, p, bg, ba, bp, bm
  double att = 0.0;
};

/// Everything the replay accumulates: worst deviation per tolerance class, sigma-normalised deviations, failures.
struct Report
{
  std::array<Worst, kTol.size()> worst{};
  Sigma sig;
  int fails = 0;

  void note(std::size_t q, double d, double r, int record)
  {
    const double lim = kTol.at(q).abs + kTol.at(q).rel * r;
    double ratio = 0.0;
    if (lim > 0.0)
      ratio = d / lim;
    else if (d > 0.0)
      ratio = 1e300;
    Worst& w = worst.at(q);
    if (!(ratio <= w.ratio) || w.record < 0)
      w = { ratio, d, r, record };
  }

  void block(std::size_t q, const double* ref, const double* got, int count, int record)
  {
    double d = 0.0, r = 0.0;
    for (int i = 0; i < count; ++i)
    {
      d = std::fmax(d, std::fabs(got[i] - ref[i]));
      r = std::fmax(r, std::fabs(ref[i]));
    }
    note(q, d, r, record);
  }

  void check(bool ok, const char* what)
  {
    if (!ok)
    {
      std::println(stderr, "FAIL: {}", what);
      ++fails;
    }
  }
};

bool fileContains(const std::string& path, const char* needle)
{
  std::ifstream is(path);
  std::stringstream ss;
  ss << is.rdbuf();
  return ss.str().find(needle) != std::string::npos;
}
/// A fix the gate stops: the NIS is the one of the first linearisation, and nothing changes.
template <typename Reporter>
void checkGatedFix(const hemerion::gnc::SquareRootFilter& ekf,
                   bool position,
                   const std::array<float, 3>& y,
                   const std::array<float, 9>& c,
                   double nis,
                   Reporter& rep)
{
  hemerion::gnc::SquareRootFilter gated = ekf;
  const auto gate = static_cast<float>(0.5 * nis);
  const auto g = position ? gated.updateGnssPosition(y.data(), c.data(), gate) :
                            gated.updateGnssVelocity(y.data(), c.data(), gate);
  rep.check(g.gated && !g.applied && !g.rejected, "gnss gated");
  rep.check(std::fabs(static_cast<double>(g.nis) - nis) <= 1e-2 * nis, "gated nis");
  rep.check(gated.state() == ekf.state() && gated.factor() == ekf.factor(), "a gated fix changes nothing");
}

}  // namespace

int main(int argc, char** argv)
{
  Report rep;
  // Generated code carries this repository's banner and its provenance (the delivery check of step 9).
  for (const char* file : { "/hemerion_ekf.c", "/hemerion_ekf.h" })
  {
    const std::string p = std::string(HEMERION_GNC_SRC_DIR) + file;
    rep.check(fileContains(p, "SPDX-License-Identifier: GPL-3.0-only"),
              "generated file carries the GPL-3.0-only banner");
    rep.check(fileContains(p, "AETHERION-GENERATED-ESTIMATOR-CODE"), "generated file carries the generator marker");
  }

  Golden g;
  // argv[1]: a golden file to replay instead of the committed one (the refusal test passes one with a wrong hash).
  const std::string goldenPath = argc > 1 ? argv[1] :
                                            std::string(HEMERION_GNC_GOLDEN_DIR) + "/nav-baro-gnss-mag19_left-"
                                                                                   "invariant_reset_relinearised.txt";
  if (!load(goldenPath, g))
  {
    std::println(stderr, "FAIL: cannot read the golden vectors");
    return 1;
  }
  // The contract: refuse a golden file made for another configuration.
  if (g.hash != hemerion::gnc::compiledConfigurationHash())
  {
    std::println(stderr,
                 "REFUSED: golden hash 0x{:016x} differs from the compiled-in hash 0x{:016x}",
                 g.hash,
                 hemerion::gnc::compiledConfigurationHash());
    return 1;
  }

  SquareRootFilter ekf;
  SquareRootFilter::State x0;
  for (std::size_t i = 0; i < x0.size(); ++i)
    x0[i] = g.state0[i];
  rep.check(ekf.initialise(g.frame.data(), g.qc.data(), x0, g.cov0.data()), "initial covariance factorises");

  /// A state block for the sigma criterion: first state index, first error-coordinate index, length.
  struct SigmaBlock
  {
    std::size_t s, e0, k;
  };
  constexpr std::array<SigmaBlock, 6> kSigmaBlocks = { {
      { 9, 3, 3 },
      { 12, 6, 3 },
      { 15, 9, 3 },
      { 18, 12, 3 },
      { 21, 15, 1 },
      { 22, 16, 3 },
  } };

  int record = 0;
  double relCov = 0.0;
  Sigma& sig = rep.sig;
  for (const Record& r : g.records)
  {
    hemerion::gnc::UpdateResult u;
    if (r.kind == "predict")
    {
      const std::array<float, 3> gyro = { static_cast<float>(r.input[0]),
                                          static_cast<float>(r.input[1]),
                                          static_cast<float>(r.input[2]) };
      const std::array<float, 3> acc = { static_cast<float>(r.input[3]),
                                         static_cast<float>(r.input[4]),
                                         static_cast<float>(r.input[5]) };
      rep.check(ekf.predict(gyro.data(), acc.data(), static_cast<float>(r.input[6])), "predict accepted");
    }
    else if (r.kind == "barometer")
    {
      u = ekf.updateBarometer(static_cast<float>(r.input[0]), static_cast<float>(r.input[1]));
    }
    else if (r.kind == "magnetometer")
    {
      const std::array<float, 3> y = { static_cast<float>(r.input[0]),
                                       static_cast<float>(r.input[1]),
                                       static_cast<float>(r.input[2]) };
      u = ekf.updateMagnetometer(y.data(), r.input.data() + 3, static_cast<float>(r.input[6]));
    }
    else
    {
      std::array<float, 3> y{};
      std::array<float, 9> c{};
      for (std::size_t i = 0; i < y.size(); ++i)
        y[i] = static_cast<float>(r.input[i]);
      for (std::size_t i = 0; i < c.size(); ++i)
        c[i] = static_cast<float>(r.input[3 + i]);
      checkGatedFix(ekf, r.kind == "gnss_position", y, c, r.nis, rep);
      u = r.kind == "gnss_position" ? ekf.updateGnssPosition(y.data(), c.data()) :
                                      ekf.updateGnssVelocity(y.data(), c.data());
    }
    if (r.kind != "predict")
    {
      rep.check(u.applied, "update applied");
      rep.note(8, std::fabs(static_cast<double>(u.nis) - r.nis), std::fabs(r.nis), record);
    }
    const auto& x = ekf.state();
    rep.block(0, r.state.data() + 0, x.data() + 0, 9, record);
    rep.block(1, r.state.data() + 9, x.data() + 9, 3, record);
    rep.block(2, r.state.data() + 12, x.data() + 12, 3, record);
    rep.block(3, r.state.data() + 15, x.data() + 15, 3, record);
    rep.block(4, r.state.data() + 18, x.data() + 18, 3, record);
    rep.block(5, r.state.data() + 21, x.data() + 21, 1, record);
    rep.block(9, r.state.data() + 22, x.data() + 22, 3, record);
    std::array<double, kCovarianceUpperDim> P{};
    ekf.covarianceUpper(P.data());
    std::array<std::size_t, kErrorDim> diag{};
    std::size_t k = 0;
    for (std::size_t i = 0; i < diag.size(); ++i)
    {
      diag[i] = k;
      k += kErrorDim - i;
    }
    for (std::size_t i = 0; i < kErrorDim; ++i)
      for (std::size_t j = i; j < kErrorDim; ++j)
      {
        const std::size_t e = diag[i] + (j - i);
        const double rr = std::sqrt(std::fabs(r.covariance[diag[i]] * r.covariance[diag[j]]));
        rep.note(6, std::fabs(P[e] - r.covariance[e]), rr, record);
        if (rr > 1e-12)
          relCov = std::fmax(relCov, std::fabs(P[e] - r.covariance[e]) / rr);
      }
    // sigma-normalised deviations (error coordinates: attitude 0-2, v 3-5, p 6-8, bg 9-11, ba 12-14, bp 15, bm 16-18)
    const auto sd = [&](std::size_t i) { return std::sqrt(r.covariance[diag[i]]); };
    {
      const std::array<double, 9> Rr = { r.state[0], r.state[1], r.state[2], r.state[3], r.state[4],
                                         r.state[5], r.state[6], r.state[7], r.state[8] };
      // delta-theta from the skew part of M = R_ref^T R_f (small angle, body axes as the LI error), row-major R
      std::array<std::array<double, 3>, 3> M{};
      for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
          for (std::size_t k = 0; k < 3; ++k)
            M[i][j] += Rr[3 * k + i] * static_cast<double>(x[3 * k + j]);
      const std::array<double, 3> dth = { 0.5 * (M[2][1] - M[1][2]),
                                          0.5 * (M[0][2] - M[2][0]),
                                          0.5 * (M[1][0] - M[0][1]) };
      for (std::size_t i = 0; i < dth.size(); ++i)
        sig.att = std::fmax(sig.att, std::fabs(dth[i]) / sd(i));
    }
    for (std::size_t b = 0; b < kSigmaBlocks.size(); ++b)
    {
      const SigmaBlock& m = kSigmaBlocks[b];
      for (std::size_t i = 0; i < m.k; ++i)
      {
        double d = static_cast<double>(x[m.s + i]) - r.state[m.s + i];
        if (m.e0 == 3 || m.e0 == 6)
        {  // velocity and position: the state is in LCI, the LI error and its sigma in body axes
          d = 0.0;
          for (std::size_t c = 0; c < 3; ++c)
            d += r.state[3 * c + i] * (static_cast<double>(x[m.s + c]) - r.state[m.s + c]);
        }
        sig.worst[b] = std::fmax(sig.worst[b], std::fabs(d) / sd(m.e0 + i));
      }
    }
    ++record;
  }
  std::println("vs 1-sigma: attitude {:.3g}, velocity {:.3g}, position {:.3g}, gyro bias {:.3g}, accel bias {:.3g}, "
               "baro bias {:.3g}",
               sig.att,
               sig.worst[0],
               sig.worst[1],
               sig.worst[2],
               sig.worst[3],
               sig.worst[4]);

  // Short replay (the committed 1 s file): the absolute set above. Long replay (a file passed as argv[1], e.g.
  // 60 s from generate_golden_vectors --duration 60): the two drift apart by a fraction of the filter's own
  // uncertainty, so the criterion is the deviation against the reference's 1-sigma (limit kSigmaLimit) and the
  // covariance's relative deviation (reported only, see below). Measured over 60 s in float32, before 2026-12-24,
  // against the reference of Aetherion eb787c2 (rank-revealing psdFactor): worst 0.053 sigma (attitude, gyro bias),
  // 0.010 sigma (accel bias), covariance 2.0 % relative. Against the earlier reference it was 0.36 sigma (accel bias):
  // that reference dropped small Qd variances, the defect a quad-precision shadow recursion found on Aetherion's side
  // (TODO-sensor-fusion.md, step 9).
  const bool longRun = g.records.size() > 1000;
  constexpr double kSigmaLimit = 0.5;
  for (std::size_t q = 0; q < kTol.size(); ++q)
  {
    const Worst& w = rep.worst[q];
    std::println("{:<11} worst d = {:.3e} at r = {:.3e} (record {}): {:.3g} x tolerance",
                 kTol[q].name,
                 w.d,
                 w.r,
                 w.record,
                 w.ratio);
    if (q == 7 || longRun)
      continue;  // innovation is inside the NIS; long runs use the sigma criterion
    rep.check(w.ratio <= 1.0, kTol[q].name);
  }
  if (longRun)
  {
    rep.check(sig.att <= kSigmaLimit && sig.worst[0] <= kSigmaLimit && sig.worst[1] <= kSigmaLimit &&
                  sig.worst[2] <= kSigmaLimit && sig.worst[3] <= kSigmaLimit && sig.worst[4] <= kSigmaLimit,
              "state deviation within the sigma limit");
    std::println("long replay: covariance worst relative deviation {:.3g} (reported, not gated), sigma limit {:.2g}",
                 relCov,
                 kSigmaLimit);
  }
  std::println("{} records, {} failures", record, rep.fails);
  return rep.fails == 0 ? 0 : 1;
}
