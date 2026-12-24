// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file navigation_filter.h
/// @brief The square-root filter fed in real time: IMU samples as they arrive, measurements by their validity time,
///        including measurements that arrive after the filter has already moved past it (TODO-sensor-fusion.md,
///        step 10).
///
/// **Ordering.** The result is defined as the in-order run Aetherion's replay harness makes (Replay.h, "Order"): each
/// IMU interval (t_k-1, t_k] is propagated with the average of its two bounding readings, and a measurement whose
/// validity time falls inside an interval splits it -- predict to the measurement's time, apply, predict the
/// remainder. A measurement exactly at t_k belongs to the interval that ends there. Measurements with equal times are
/// applied in arrival order; a GNSS fix applies its position before its velocity.
///
/// **Delayed measurements: rewind and replay.** A GNSS fix arrives after its validity time -- the receiver's latency,
/// plus the transport -- by which time the filter has propagated past it. The filter keeps one snapshot per IMU sample
/// (the state after that interval and every measurement in it) and every measurement still inside that window. A late
/// measurement restores the snapshot just before its validity time and replays the intervals after it, applying the
/// buffered measurements in time order, so the outcome is the in-order one, independent of arrival order. The window
/// is `kHistory` - 1 IMU intervals; a measurement older than that is refused and counted. A measurement stamped after
/// the newest IMU sample is held until the IMU reaches it.
///
/// **Cost.** One snapshot is a whole SquareRootFilter (about 2.4 KB), so `kHistory` = 64 is about 170 KB, and a fix
/// delayed by d seconds costs d / dt_imu extra predictions. Both are fine on the H743 host build; the target build
/// (step 11) is where they are to be measured.
///
/// **Gating (step 11).** With a GateConfig set, a measurement whose NIS exceeds its kind's limit is not applied; the
/// update reports `gated`, the counters of the sensor in the snapshot move, and `sensorHealth()` says whether the last
/// `unhealthyAfter` measurements of that sensor were all gated. The decision is part of the in-order run: a rewind
/// re-makes it, from the snapshot restored, so it too is independent of arrival order. The default gates nothing.
///
/// What is not here: fault logic beyond that account (navigation_faults.h maps it onto the FaultRegistry), alignment
/// and reinitialisation (step 11). Without a gate every measurement that reaches the filter is applied unless the
/// update itself refuses it (non-finite input, non-positive innovation covariance).
#pragma once

#include <cstddef>
#include <cstdint>

#include <etl/array.h>
#include <etl/circular_buffer.h>
#include <etl/vector.h>

#include "hemerion/gnc/geodesy.h"
#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/sqrt_filter.h"

namespace hemerion::gnc
{

/// One IMU sample on the filter's time base (seconds since the frame epoch).
struct ImuReading
{
  double t_s = 0.0;
  etl::array<float, 3> gyro_rad_s{};
  etl::array<float, 3> accel_m_s2{};
};

/// The kind of a measurement is the sensor it came from (sqrt_filter.h).
using MeasurementKind = SensorId;

/// The innovation gate and the health rule built on it (step 11). The default gates nothing, so a filter that is not
/// told otherwise behaves exactly as it did before the gate existed.
///
/// A measurement is gated when its whole-measurement NIS (z^T S^-1 z, 3 degrees of freedom for a GNSS position or
/// velocity, 1 for the barometer) exceeds the limit for its kind. The limit is a chi-square quantile for the
/// false-alarm rate the flight can afford: 16.27 (3 dof) and 10.83 (1 dof) are the 0.1 % points. The gate is judged
/// against the filter's own covariance, which grows while measurements are refused, so a sensor that has been refused
/// for long enough passes again once the filter is unsure enough to believe it; a filter that has diverged *with* a
/// small covariance is the case this cannot rescue, and is why `unhealthyAfter` exists (alignment and reinitialisation,
/// the next item of step 11, are the way back).
struct GateConfig
{
  etl::array<float, kSensorCount> nisLimit{ kNoGate, kNoGate, kNoGate };  ///< indexed by SensorId
  /// A sensor is unhealthy while this many of its measurements in a row have been gated; it recovers with the first
  /// one that passes.
  std::uint32_t unhealthyAfter = 10;
};

/// The gate's account of one sensor, for the fault logic.
struct SensorHealth
{
  std::uint32_t consecutiveGated = 0;
  std::uint32_t totalGated = 0;
  bool unhealthy = false;
};

/// What became of a measurement handed to the filter.
enum class FusionStatus : std::uint8_t
{
  kApplied,     ///< applied now, by re-running the intervals since its validity time; its update is queued
  kPending,     ///< stamped after the newest IMU sample: held, applied when the IMU reaches it
  kTooOld,      ///< validity time at or before the oldest snapshot: refused
  kBufferFull,  ///< the measurement buffer is full: refused
  kNotStarted,  ///< the filter has not been initialised
};

/// One update as it was first applied: for the log beside the estimate.
struct AppliedUpdate
{
  double t_s = 0.0;             ///< validity time
  double appliedAtImu_s = 0.0;  ///< newest IMU time when it was applied: t_s plus how late it was
  MeasurementKind kind = MeasurementKind::kGnssPosition;
  UpdateResult result;
  std::uint32_t replayedIntervals = 0;  ///< IMU intervals re-run to apply it (0: held until the IMU reached it)
};

/// Counters for the log and the console summary.
struct NavigationCounters
{
  std::uint32_t imuSamples = 0;
  std::uint32_t imuOutOfOrder = 0;  ///< samples not after the newest one: skipped
  std::uint32_t predictFailures = 0;
  std::uint32_t measurementsApplied = 0;
  std::uint32_t measurementsRejected = 0;  ///< refused by the update itself
  std::uint32_t measurementsGated = 0;     ///< stopped by the innovation gate (not counted as applied or rejected)
  std::uint32_t measurementsTooOld = 0;
  std::uint32_t measurementsBufferFull = 0;
  std::uint32_t rewinds = 0;            ///< measurements that arrived after the filter had passed their time
  std::uint32_t replayedIntervals = 0;  ///< IMU intervals re-run for them, in all
};

/// @tparam kHistory IMU snapshots kept; the rewind window is kHistory - 1 IMU intervals.
/// @tparam kMeasurements measurements buffered at once (the window's worth, plus those not yet reached).
/// @tparam kApplied applied updates queued for the caller between drains.
template <std::size_t kHistory = 64, std::size_t kMeasurements = 96, std::size_t kApplied = 32>
class NavigationFilter
{
  static_assert(kHistory >= 2, "a rewind needs at least one interval");

public:
  /// Start at t0 with state x0 and covariance P0 (upper triangle, error coordinates). False if P0 does not factorise.
  [[nodiscard]] bool initialise(const LciFrame& frame,
                                const etl::array<double, kNoiseDim>& qcDiag,
                                double t0_s,
                                const SquareRootFilter::State& x0,
                                const etl::array<double, kCovarianceUpperDim>& P0Upper)
  {
    nodes_.clear();
    measurements_.clear();
    applied_.clear();
    counters_ = {};
    frame_ = frame;
    Node first;
    first.t_s = t0_s;
    first.hasReading = false;
    const etl::array<double, kFrameDim> packedFrame = frame.packed();
    if (!first.filter.initialise(packedFrame.data(), qcDiag.data(), x0, P0Upper.data()))
      return false;
    nodes_.push(first);
    return true;
  }

  [[nodiscard]] bool initialised() const { return !nodes_.empty(); }

  /// Set the gate. Call it before the first measurement: a change later is applied to measurements from then on, and
  /// to those a rewind re-runs, so the estimate would no longer be the in-order one for the earlier ones.
  void setGate(const GateConfig& gate) { gate_ = gate; }
  [[nodiscard]] const GateConfig& gate() const { return gate_; }

  /// The gate's account of `kind` as of the current estimate.
  [[nodiscard]] SensorHealth sensorHealth(MeasurementKind kind) const
  {
    SensorHealth h;
    if (nodes_.empty())
      return h;
    const SensorHealthCounters& c = nodes_.back().filter.health(kind);
    h.consecutiveGated = c.consecutiveGated;
    h.totalGated = c.totalGated;
    h.unhealthy = gate_.unhealthyAfter > 0 && c.consecutiveGated >= gate_.unhealthyAfter;
    return h;
  }

  /// Propagate to the sample's time, applying every buffered measurement that falls in the interval. A sample stamped
  /// exactly at the initial time is not a step: it becomes the reading the first interval averages with.
  void addImu(const ImuReading& reading)
  {
    if (nodes_.empty())
      return;
    const Node& last = nodes_.back();
    if (nodes_.size() == 1 && !last.hasReading && reading.t_s == last.t_s)
    {
      // A sample stamped at the initial time: it bounds the first interval, as in the replay, where the filter
      // starts at the first IMU sample.
      nodes_.back().reading = reading;
      nodes_.back().hasReading = true;
      ++counters_.imuSamples;
      return;
    }
    if (!(reading.t_s > last.t_s))
    {
      ++counters_.imuOutOfOrder;
      return;
    }
    Node next;
    next.t_s = reading.t_s;
    next.reading = reading;
    next.hasReading = true;
    next.filter = last.filter;
    runInterval(next.filter, last, next);
    nodes_.push(next);  // overwrites the oldest snapshot when full
    ++counters_.imuSamples;
    pruneMeasurements();
  }

  /// A GNSS fix valid at t: its position, then (when it carries one) its velocity. A late fix costs one rewind for
  /// both, with the same result as one for each.
  FusionStatus addGnss(double t_s, const GnssReading& fix)
  {
    std::size_t start = 0;
    const FusionStatus position =
        insert(t_s, MeasurementKind::kGnssPosition, gnssPositionMeasurement(frame_, fix, t_s), 0.0F, 0.0F, start);
    if (position != FusionStatus::kApplied && position != FusionStatus::kPending)
      return position;
    FusionStatus status = position;
    if (fix.hasVelocity)
      status =
          insert(t_s, MeasurementKind::kGnssVelocity, gnssVelocityMeasurement(frame_, fix, t_s), 0.0F, 0.0F, start);
    if (position == FusionStatus::kApplied)
      replayFrom(start);
    return status;
  }

  /// A barometer conversion valid at t: static pressure, and the pressure-altitude sigma to give the filter.
  FusionStatus addBarometer(double t_s, double pressure_pa, float sigma_m)
  {
    std::size_t start = 0;
    const FusionStatus status = insert(
        t_s, MeasurementKind::kBarometer, {}, static_cast<float>(pressureAltitude_m(pressure_pa)), sigma_m, start);
    if (status == FusionStatus::kApplied)
      replayFrom(start);
    return status;
  }

  /// The current estimate: the filter after the newest IMU sample.
  [[nodiscard]] const SquareRootFilter& filter() const { return nodes_.back().filter; }
  /// Time of the current estimate.
  [[nodiscard]] double time() const { return nodes_.back().t_s; }
  [[nodiscard]] const LciFrame& frame() const { return frame_; }
  [[nodiscard]] const NavigationCounters& counters() const { return counters_; }

  /// Updates applied since the last call, in the order they were first applied. A measurement re-applied during a
  /// rewind is not reported again.
  [[nodiscard]] const etl::vector<AppliedUpdate, kApplied>& appliedUpdates() const { return applied_; }
  void clearAppliedUpdates() { applied_.clear(); }

private:
  struct Node
  {
    double t_s = 0.0;
    ImuReading reading;
    bool hasReading = false;
    SquareRootFilter filter;
  };

  struct Measurement
  {
    double t_s = 0.0;
    std::uint32_t sequence = 0;
    MeasurementKind kind = MeasurementKind::kGnssPosition;
    LciMeasurement lci;
    float baroAltitude_m = 0.0F;
    float baroSigma_m = 0.0F;
    bool reported = false;
    std::uint32_t replayedIntervals = 0;
  };

  /// Buffer a measurement. kApplied: it is late, and the caller must replayFrom(start), the newest snapshot strictly
  /// earlier than t. Measurements of one time may be buffered together and replayed once.
  FusionStatus insert(double t_s,
                      MeasurementKind kind,
                      const LciMeasurement& lci,
                      float baroAltitude_m,
                      float baroSigma_m,
                      std::size_t& start)
  {
    if (nodes_.empty())
      return FusionStatus::kNotStarted;
    if (!(t_s > nodes_.front().t_s))
    {
      ++counters_.measurementsTooOld;
      return FusionStatus::kTooOld;
    }
    if (measurements_.full())
    {
      ++counters_.measurementsBufferFull;
      return FusionStatus::kBufferFull;
    }
    Measurement m;
    m.t_s = t_s;
    m.sequence = nextSequence_++;
    m.kind = kind;
    m.lci = lci;
    m.baroAltitude_m = baroAltitude_m;
    m.baroSigma_m = baroSigma_m;

    const bool pending = t_s > nodes_.back().t_s;
    // Otherwise the filter is already past t: restart from the newest snapshot strictly earlier than t (the interval
    // it starts contains t) and re-run every interval after it.
    std::size_t j = nodes_.size() - 1;
    while (!pending && j > 0 && !(nodes_[j].t_s < t_s))
      --j;
    if (!pending)
      m.replayedIntervals = static_cast<std::uint32_t>(nodes_.size() - 1 - j);

    // Sorted by time, ties in arrival order.
    auto it = measurements_.begin();
    while (it != measurements_.end() && !(t_s < it->t_s))
      ++it;
    measurements_.insert(it, m);
    if (pending)
      return FusionStatus::kPending;
    start = j;
    return FusionStatus::kApplied;
  }

  /// Restore snapshot `start` and re-run every interval after it, with the measurements now buffered.
  void replayFrom(std::size_t start)
  {
    ++counters_.rewinds;
    counters_.replayedIntervals += static_cast<std::uint32_t>(nodes_.size() - 1 - start);
    SquareRootFilter f = nodes_[start].filter;
    for (std::size_t k = start + 1; k < nodes_.size(); ++k)
    {
      runInterval(f, nodes_[k - 1], nodes_[k]);
      nodes_[k].filter = f;
    }
  }

  /// Propagate f over (a.t, b.t] with the readings held at the average of the two bounding samples (b's alone when a
  /// has none: the interval after initialisation), applying the measurements in the interval in order.
  void runInterval(SquareRootFilter& f, const Node& a, const Node& b)
  {
    etl::array<float, 3> gyro = b.reading.gyro_rad_s;
    etl::array<float, 3> accel = b.reading.accel_m_s2;
    if (a.hasReading)
    {
      for (std::size_t i = 0; i < 3; ++i)
      {
        gyro[i] = 0.5F * (a.reading.gyro_rad_s[i] + b.reading.gyro_rad_s[i]);
        accel[i] = 0.5F * (a.reading.accel_m_s2[i] + b.reading.accel_m_s2[i]);
      }
    }
    double tCur = a.t_s;
    for (Measurement& m : measurements_)
    {
      if (!(m.t_s > a.t_s))
        continue;
      if (m.t_s > b.t_s)
        break;
      if (m.t_s > tCur)
      {
        predict(f, gyro, accel, m.t_s - tCur);
        tCur = m.t_s;
      }
      apply(f, m, b.t_s);
    }
    if (b.t_s > tCur)
      predict(f, gyro, accel, b.t_s - tCur);
  }

  void predict(SquareRootFilter& f, const etl::array<float, 3>& gyro, const etl::array<float, 3>& accel, double dt_s)
  {
    if (!f.predict(gyro.data(), accel.data(), static_cast<float>(dt_s)))
      ++counters_.predictFailures;
  }

  void apply(SquareRootFilter& f, Measurement& m, double intervalEnd_s)
  {
    UpdateResult r;
    const float limit = gate_.nisLimit[static_cast<std::size_t>(m.kind)];
    switch (m.kind)
    {
      case MeasurementKind::kGnssPosition:
        r = f.updateGnssPosition(m.lci.y.data(), m.lci.cov.data(), limit);
        break;
      case MeasurementKind::kGnssVelocity:
        r = f.updateGnssVelocity(m.lci.y.data(), m.lci.cov.data(), limit);
        break;
      case MeasurementKind::kBarometer:
        r = f.updateBarometer(m.baroAltitude_m, m.baroSigma_m, limit);
        break;
    }
    if (m.reported)
      return;
    m.reported = true;
    if (r.applied)
      ++counters_.measurementsApplied;
    else if (r.gated)
      ++counters_.measurementsGated;
    else
      ++counters_.measurementsRejected;
    if (!applied_.full())
    {
      AppliedUpdate u;
      u.t_s = m.t_s;
      // During a rewind the newest snapshot is later than the interval being re-run; when the IMU reaches a held
      // measurement, the interval being run is the newest.
      const double newest = nodes_.back().t_s;
      u.appliedAtImu_s = newest > intervalEnd_s ? newest : intervalEnd_s;
      u.kind = m.kind;
      u.result = r;
      u.replayedIntervals = m.replayedIntervals;
      applied_.push_back(u);
    }
  }

  /// Forget measurements the oldest snapshot is already past: no rewind can reach them.
  void pruneMeasurements()
  {
    const double oldest = nodes_.front().t_s;
    auto it = measurements_.begin();
    while (it != measurements_.end() && !(it->t_s > oldest))
      ++it;
    measurements_.erase(measurements_.begin(), it);
  }

  LciFrame frame_;
  GateConfig gate_;
  etl::circular_buffer<Node, kHistory> nodes_;
  etl::vector<Measurement, kMeasurements> measurements_;
  etl::vector<AppliedUpdate, kApplied> applied_;
  NavigationCounters counters_;
  std::uint32_t nextSequence_ = 0;
};

}  // namespace hemerion::gnc
