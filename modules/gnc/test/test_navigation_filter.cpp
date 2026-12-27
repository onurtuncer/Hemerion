// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file test_navigation_filter.cpp
/// @brief NavigationFilter: the ordering it promises (navigation_filter.h) and its delayed-measurement handling.
///
/// The scenario is synthetic -- level flight at the check-case 11 trim point, a constant IMU reading at 100 Hz, GNSS
/// at 5 Hz, a barometer at 25 Hz -- because what is tested is bookkeeping, not estimation quality: the same
/// measurements must give the same estimate whether they arrive on time, late, or out of order, and that estimate must
/// be the one a hand-written in-order sequence of predict / update calls gives.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <numbers>
#include <print>

#include "hemerion/fault/fault_registry.h"
#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/navigation_faults.h"
#include "hemerion/gnc/navigation_filter.h"
#include "hemerion/gnc/sqrt_filter.h"

namespace
{
using namespace hemerion::gnc;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kImuDt = 0.01;
/// Failures so far (a function-local counter: no mutable global).
int& fails()
{
  static int count = 0;
  return count;
}

void check(bool ok, const char* what)
{
  if (!ok)
  {
    std::println(stderr, "FAIL: {}", what);
    ++fails();
  }
}

struct Setup
{
  LciFrame frame = LciFrame::fromGeodetic({ 36.019167 * kDeg, -75.674444 * kDeg, 3052.0 }, 0.0);
  etl::array<double, kNoiseDim> qc = processNoiseDiagonal({});
  SquareRootFilter::State x0{};
  etl::array<double, kCovarianceUpperDim> P0{};

  Setup()
  {
    GeodeticState g;
    g.position = { 36.019167 * kDeg, -75.674444 * kDeg, 3052.0 };
    g.v_ned = { 150.0, 0.0, 0.0 };
    x0 = stateFromGeodetic(frame, g, 0.0);
    P0 = initialCovarianceUpper(x0, InitialSigma{});
  }
};

ImuReading imuAt(std::size_t k)
{
  ImuReading r;
  r.t_s = static_cast<double>(k) * kImuDt;
  // A slow turn and a level-flight specific force with a small wobble, so consecutive readings differ and the
  // trapezoidal average matters.
  const auto w = static_cast<float>(1e-3 * std::sin(0.3 * r.t_s));
  r.gyro_rad_s = { w, 2e-3F, 1e-2F + w };
  r.accel_m_s2 = { 0.05F + w, -0.02F, -9.79F - w };
  return r;
}

GnssReading fixAt(double t)
{
  GnssReading f;
  // About 150 m/s north, slightly off, so the update moves the state.
  f.position = { (36.019167 + 150.0 * t / 111000.0) * kDeg, -75.674444 * kDeg, 3052.0 + 0.5 * std::sin(t) };
  f.v_ned = { 150.3, 0.2, -0.1 };
  f.hasVelocity = true;
  f.horizontalSigma_m = 1.5;
  f.verticalSigma_m = 3.0;
  f.speedSigma_m_s = 0.2;
  return f;
}

/// Off the IMU grid, one in every fifth interval: 20 Hz.
constexpr double magTime(std::size_t i) { return 0.0171 + (0.05 * static_cast<double>(i)); }

MagReading magAt(double t)
{
  MagReading m;
  m.reference_ned_ut = { 21.0, -4.2, 43.5 };
  const auto w = static_cast<float>(0.2 * std::sin(3.0 * t));
  m.field_ut = { 21.4F + w, -4.0F, 43.1F - w };
  return m;
}

double maxStateDifference(const SquareRootFilter& a, const SquareRootFilter& b)
{
  double d = 0.0;
  for (std::size_t i = 0; i < kStateDim; ++i)
    d = std::fmax(d, std::fabs(static_cast<double>(a.state()[i]) - static_cast<double>(b.state()[i])));
  for (std::size_t i = 0; i < kErrorDim * kErrorDim; ++i)
    d = std::fmax(d, std::fabs(static_cast<double>(a.factor()[i]) - static_cast<double>(b.factor()[i])));
  return d;
}

/// About 215 KB each: the tests keep them on the heap, because a Windows stack is 1 MB.
using Nav = NavigationFilter<64, 96, 64>;

/// GNSS validity times: 0.2 s apart, off the IMU grid; barometer every 0.04 s, on it.
constexpr double gnssTime(std::size_t i) { return 0.103 + 0.2 * static_cast<double>(i); }

void testDelayedEqualsOnTime()
{
  const Setup s;
  constexpr std::size_t n = 300;
  // On time: each fix handed over before the IMU reaches it (held, applied in its interval). Late: the same fix
  // handed over 0.17 s after its validity time (the window is 63 intervals). Both get the fixes whose delayed
  // arrival falls inside the run.
  const auto aOwner = std::make_unique<Nav>();
  Nav& a = *aOwner;
  const auto bOwner = std::make_unique<Nav>();
  Nav& b = *bOwner;
  check(a.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "initialise a");
  check(b.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "initialise b");
  constexpr std::size_t delay = 17;
  std::size_t gA = 0;
  std::size_t gB = 0;
  const double lastFixTime = static_cast<double>(n - delay) * kImuDt;
  for (std::size_t k = 1; k <= n; ++k)
  {
    const double t = static_cast<double>(k) * kImuDt;
    while (gnssTime(gA) <= t + 1e-12 && gnssTime(gA) <= lastFixTime)
    {
      (void)a.addGnss(gnssTime(gA), fixAt(gnssTime(gA)));
      ++gA;
    }
    if (k % 4 == 0)
    {
      (void)a.addBarometer(t, 69680.0 + static_cast<double>(k), 1.0F);
      (void)b.addBarometer(t, 69680.0 + static_cast<double>(k), 1.0F);
    }
    a.addImu(imuAt(k));
    b.addImu(imuAt(k));
    while (gnssTime(gB) + static_cast<double>(delay) * kImuDt <= t + 1e-12)
    {
      check(b.addGnss(gnssTime(gB), fixAt(gnssTime(gB))) == FusionStatus::kApplied, "late fix applied");
      ++gB;
    }
  }
  check(gA == gB, "both runs got the same fixes");
  check(a.counters().measurementsRejected == 0 && a.sensorHealth(MeasurementKind::kMagnetometer).totalGated == 0,
        "nothing refused");
  check(gB > 10, "the late run got fixes");
  // The same floating-point operations in the same order: bit-identical, not just close.
  const double diff = maxStateDifference(a.filter(), b.filter());
  if (diff != 0.0)
    std::println(stderr, "delayed vs on-time: max difference {:.3g}", diff);
  check(diff == 0.0, "delayed delivery gives the on-time estimate");
  check(b.counters().rewinds == gB, "every late fix is one rewind, for its position and velocity together");
  check(a.counters().rewinds == 0, "on-time run never rewinds");
  check(a.counters().measurementsApplied == b.counters().measurementsApplied, "same number of updates");

  // Each late update is reported once, with its delay.
  bool sawLate = false;
  for (const AppliedUpdate& u : b.appliedUpdates())
  {
    if (u.kind == MeasurementKind::kBarometer)
      continue;
    sawLate = true;
    check(u.replayedIntervals == delay || u.replayedIntervals == delay + 1, "replayed intervals cover the delay");
    check(u.appliedAtImu_s - u.t_s > 0.16 && u.appliedAtImu_s - u.t_s < 0.18, "applied-at time carries the delay");
  }
  check(sawLate, "late updates reported");
}

void testOrderMatchesManualSequence()
{
  const Setup s;
  const auto navOwner = std::make_unique<Nav>();
  Nav& nav = *navOwner;
  check(nav.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "initialise nav");
  SquareRootFilter ref;
  const etl::array<double, kFrameDim> frame = s.frame.packed();
  check(ref.initialise(frame.data(), s.qc.data(), s.x0, s.P0.data()), "initialise ref");

  // Interval (0, 0.01]: first reading alone. A fix at 0.004 splits it; a baro exactly at 0.01 ends it.
  // Interval (0.01, 0.02]: average of readings 1 and 2, no measurement.
  const GnssReading fix = fixAt(0.004);
  (void)nav.addGnss(0.004, fix);
  (void)nav.addBarometer(0.01, 69700.0, 1.0F);
  nav.addImu(imuAt(1));
  nav.addImu(imuAt(2));

  const ImuReading r1 = imuAt(1);
  const ImuReading r2 = imuAt(2);
  check(ref.predict(r1.gyro_rad_s.data(), r1.accel_m_s2.data(), 0.004F), "ref predict 1");
  const LciMeasurement p = gnssPositionMeasurement(s.frame, fix, 0.004);
  const LciMeasurement v = gnssVelocityMeasurement(s.frame, fix, 0.004);
  (void)ref.updateGnssPosition(p.y.data(), p.cov.data());
  (void)ref.updateGnssVelocity(v.y.data(), v.cov.data());
  check(ref.predict(r1.gyro_rad_s.data(), r1.accel_m_s2.data(), static_cast<float>(0.01 - 0.004)), "ref predict 2");
  (void)ref.updateBarometer(static_cast<float>(pressureAltitude_m(69700.0)), 1.0F);
  etl::array<float, 3> g{};
  etl::array<float, 3> a{};
  for (std::size_t i = 0; i < 3; ++i)
  {
    g[i] = 0.5F * (r1.gyro_rad_s[i] + r2.gyro_rad_s[i]);
    a[i] = 0.5F * (r1.accel_m_s2[i] + r2.accel_m_s2[i]);
  }
  check(ref.predict(g.data(), a.data(), static_cast<float>(0.02 - 0.01)), "ref predict 3");

  const double diff = maxStateDifference(nav.filter(), ref);
  if (diff != 0.0)
    std::println(stderr, "navigation filter vs manual sequence: max difference {:.3g}", diff);
  check(diff == 0.0, "the filter's order is the documented one");
  check(nav.counters().measurementsApplied == 3, "three updates applied");
  check(nav.appliedUpdates().size() == 3 && nav.appliedUpdates()[0].kind == MeasurementKind::kGnssPosition &&
            nav.appliedUpdates()[1].kind == MeasurementKind::kGnssVelocity &&
            nav.appliedUpdates()[2].kind == MeasurementKind::kBarometer,
        "position, then velocity, then barometer");
}

void testWindowAndRefusals()
{
  const Setup s;
  const auto navOwner = std::make_unique<NavigationFilter<8, 4, 8>>();
  NavigationFilter<8, 4, 8>& nav = *navOwner;
  check(nav.addBarometer(0.1, 70000.0, 1.0F) == FusionStatus::kNotStarted, "not started");
  check(nav.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "initialise");
  check(nav.addBarometer(0.0, 70000.0, 1.0F) == FusionStatus::kTooOld, "at the initial time: too old");
  // A sample at the initial time is adopted as the first interval's left reading, not skipped as out of order.
  nav.addImu(imuAt(0));
  check(nav.counters().imuSamples == 1 && nav.counters().imuOutOfOrder == 0, "sample at t0 adopted");
  for (std::size_t k = 1; k <= 20; ++k)
    nav.addImu(imuAt(k));
  // Snapshots now hold t = 0.13 .. 0.20.
  check(nav.addBarometer(0.13, 70000.0, 1.0F) == FusionStatus::kTooOld, "at the oldest snapshot: too old");
  check(nav.addBarometer(0.135, 70000.0, 1.0F) == FusionStatus::kApplied, "inside the window: applied");
  check(nav.counters().rewinds == 1 && nav.counters().replayedIntervals == 7, "rewound over the whole window");
  check(nav.addBarometer(0.5, 70000.0, 1.0F) == FusionStatus::kPending, "ahead of the IMU: pending");
  nav.addImu(imuAt(21));
  check(nav.counters().measurementsApplied == 1, "pending not applied before the IMU reaches it");
  for (std::size_t k = 22; k <= 50; ++k)
    nav.addImu(imuAt(k));
  check(nav.counters().measurementsApplied == 2, "pending applied when the IMU reached it");

  // Out-of-order IMU is skipped and counted.
  nav.addImu(imuAt(40));
  check(nav.counters().imuOutOfOrder == 1, "out-of-order IMU counted");
  check(nav.time() == imuAt(50).t_s, "time unchanged by a stale sample");

  // The measurement buffer (4): the one at 0.5 s is still inside the window (snapshots 0.43 .. 0.50), so it is
  // kept for a rewind; three ahead of the IMU fill the rest.
  for (std::size_t i = 0; i < 3; ++i)
    check(nav.addBarometer(1.0 + 0.1 * static_cast<double>(i), 70000.0, 1.0F) == FusionStatus::kPending, "fill");
  check(nav.addBarometer(2.0, 70000.0, 1.0F) == FusionStatus::kBufferFull, "buffer full");
  check(nav.counters().measurementsTooOld == 2 && nav.counters().measurementsBufferFull == 1, "refusals counted");
}

/// The innovation gate (step 11): a measurement far outside its innovation is not applied and leaves the filter exactly
/// as it was; the decision is the same whether the measurement arrives on time or after a rewind; and the health
/// account follows, through to the FaultRegistry.
void testGate()
{
  const Setup s;
  GateConfig gate;
  gate.nisLimit[static_cast<std::size_t>(MeasurementKind::kBarometer)] = 10.83F;
  gate.unhealthyAfter = 3;

  // 50 kPa is a pressure altitude of about 5.5 km; the filter is at 3 km and the barometer sigma is 1 m.
  constexpr double kBadPa = 50000.0;
  const auto start = [&](Nav& nav, bool gated) {
    if (gated)
      nav.setGate(gate);
    check(nav.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "gate: initialise");
    nav.addImu(imuAt(0));
  };
  const auto fly = [](Nav& nav, std::size_t from, std::size_t to) {
    for (std::size_t k = from; k <= to; ++k)
      nav.addImu(imuAt(k));
  };

  // 1. Gated: counted, reported, and the estimate is the one of a filter that never saw the measurement.
  const auto withBadOwner = std::make_unique<Nav>();
  Nav& withBad = *withBadOwner;
  const auto withoutOwner = std::make_unique<Nav>();
  Nav& without = *withoutOwner;
  start(withBad, true);
  start(without, true);
  check(withBad.addBarometer(0.10, kBadPa, 1.0F) == FusionStatus::kPending, "gate: pending");
  fly(withBad, 1, 30);
  fly(without, 1, 30);
  check(withBad.counters().measurementsGated == 1 && withBad.counters().measurementsApplied == 0 &&
            withBad.counters().measurementsRejected == 0,
        "gate: counted as gated, not applied or rejected");
  check(withBad.appliedUpdates().size() == 1 && withBad.appliedUpdates()[0].result.gated &&
            !withBad.appliedUpdates()[0].result.applied && withBad.appliedUpdates()[0].result.nis > 10.83F,
        "gate: reported as gated, with its NIS");
  check(maxStateDifference(withBad.filter(), without.filter()) == 0.0, "gate: a gated measurement changes nothing");
  const SensorHealth h1 = withBad.sensorHealth(MeasurementKind::kBarometer);
  check(h1.consecutiveGated == 1 && h1.totalGated == 1 && !h1.unhealthy, "gate: one gated is not yet unhealthy");

  // 2. Without a gate the same measurement is applied: the gate is what stopped it.
  const auto openOwner = std::make_unique<Nav>();
  Nav& open = *openOwner;
  start(open, false);
  open.addBarometer(0.10, kBadPa, 1.0F);
  fly(open, 1, 30);
  check(open.counters().measurementsApplied == 1 && open.counters().measurementsGated == 0, "gate: off by default");
  check(maxStateDifference(open.filter(), without.filter()) > 0.0, "gate: the ungated measurement moved the state");

  // 3. The decision does not depend on arrival order: late (rewind) equals on time (held until the IMU arrives).
  const auto lateOwner = std::make_unique<Nav>();
  Nav& late = *lateOwner;
  start(late, true);
  fly(late, 1, 30);
  check(late.addBarometer(0.10, kBadPa, 1.0F) == FusionStatus::kApplied,
        "gate: late measurement accepted for a rewind");
  check(late.counters().rewinds == 1 && late.counters().measurementsGated == 1, "gate: gated after a rewind");
  check(maxStateDifference(late.filter(), withBad.filter()) == 0.0, "gate: late equals on time");
  check(late.sensorHealth(MeasurementKind::kBarometer).consecutiveGated == 1, "gate: counters survive a rewind once");

  // 4. Health: unhealthy after three in a row, raised in the registry, recovered by the first measurement that passes.
  hemerion::fault::FaultRegistry registry;
  check(registerNavigationFaults(registry) == hemerion::fault::FaultRegistryError::kNone, "gate: faults registered");
  const auto navOwner = std::make_unique<Nav>();
  Nav& nav = *navOwner;
  start(nav, true);
  fly(nav, 1, 10);
  for (std::size_t i = 0; i < 3; ++i)
  {
    fly(nav, 11 + 10 * i, 20 + 10 * i);
    check(nav.addBarometer(0.105 + 0.1 * static_cast<double>(i), kBadPa, 1.0F) == FusionStatus::kApplied,
          "gate: rewound");
    updateNavigationFaults(nav, registry);
    check(registry.is_active(kFaultBarometerUnhealthy) == (i == 2), "gate: fault raised on the third");
  }
  check(nav.sensorHealth(MeasurementKind::kBarometer).unhealthy, "gate: unhealthy after three in a row");
  check(!nav.sensorHealth(MeasurementKind::kGnssPosition).unhealthy && !registry.is_active(kFaultGnssPositionUnhealthy),
        "gate: other sensors unaffected");
  // The same pressure with a sigma wide enough to believe it passes the gate and clears the count.
  check(nav.addBarometer(0.355, kBadPa, 1.0e6F) == FusionStatus::kApplied, "gate: wide measurement accepted");
  updateNavigationFaults(nav, registry);
  check(nav.counters().measurementsApplied == 1 &&
            nav.sensorHealth(MeasurementKind::kBarometer).consecutiveGated == 0 &&
            !registry.is_active(kFaultBarometerUnhealthy),
        "gate: recovered by the first measurement that passes");
  check(nav.sensorHealth(MeasurementKind::kBarometer).totalGated == 3, "gate: the total keeps the history");
}

/// A spread replay (setReplayBudget) against the immediate one, on the same late fixes: never more than the budget per
/// step, the same estimate bit for bit whenever it has caught up, and it does catch up.
void testSpreadReplay()
{
  const Setup s;
  const auto refusedOwner = std::make_unique<Nav>();
  Nav& refused = *refusedOwner;
  check(!refused.setReplayBudget(1), "spread: a budget of one never catches up and is refused");
  // The last delay leaves the replay's start at the oldest snapshot, which the next IMU sample drops.
  for (const std::size_t delay : { 1U, 10U, 17U, 40U, 63U })
    for (const std::uint32_t budget : { 2U, 4U, 9U })
    {
      const auto aOwner = std::make_unique<Nav>();
      Nav& a = *aOwner;
      const auto bOwner = std::make_unique<Nav>();
      Nav& b = *bOwner;
      check(a.initialise(s.frame, s.qc, 0.0, s.x0, s.P0) && b.initialise(s.frame, s.qc, 0.0, s.x0, s.P0),
            "spread: initialise");
      check(b.setReplayBudget(budget), "spread: budget accepted");
      std::size_t fixes = 0;
      std::size_t caughtUp = 0;
      std::size_t longest = 0;
      std::size_t running = 0;
      for (std::size_t k = 1; k <= 680; ++k)
      {
        const double t = static_cast<double>(k) * kImuDt;
        if (k % 100 == 0)
        {
          // Off the grid, so the interval is split, and valid `delay` intervals before the newest IMU sample.
          const double valid = (static_cast<double>(k - 1 - delay) + 0.3) * kImuDt;
          check(a.addGnss(valid, fixAt(valid)) == FusionStatus::kApplied, "spread: immediate");
          check(b.addGnss(valid, fixAt(valid)) == FusionStatus::kReplaying, "spread: accepted");
          ++fixes;
        }
        if (k % 100 == 3)
        {
          // A second late one while the first is still being replayed, sometimes ahead of the replay, sometimes behind.
          const double valid = (static_cast<double>(k - 6) + 0.5) * kImuDt;
          (void)a.addBarometer(valid, 69690.0, 1.0F);
          (void)b.addBarometer(valid, 69690.0, 1.0F);
        }
        if (k % 4 == 0)
        {
          (void)a.addBarometer(t, 69680.0 + static_cast<double>(k), 1.0F);
          (void)b.addBarometer(t, 69680.0 + static_cast<double>(k), 1.0F);
        }
        const std::uint32_t before = b.counters().replayedIntervals;
        a.addImu(imuAt(k));
        b.addImu(imuAt(k));
        check(b.counters().replayedIntervals - before <= budget, "spread: within the budget");
        running = b.replaying() ? running + 1 : 0;
        longest = running > longest ? running : longest;
        if (!b.replaying())
        {
          ++caughtUp;
          check(maxStateDifference(a.filter(), b.filter()) == 0.0, "spread: caught up, the immediate estimate");
        }
      }
      check(fixes == 6 && !b.replaying(), "spread: the last replay has caught up");
      check(longest <= delay / (budget - 1) + 8, "spread: catches up in about delay / (budget - 1) steps");
      check(caughtUp > 0 && a.counters().predictFailures + b.counters().predictFailures == 0, "spread: ran");
      check(a.counters().measurementsApplied == b.counters().measurementsApplied, "spread: every measurement once");
    }
}

}  // namespace

/// The magnetometer: a late reading gives the on-time estimate, at once or spread; and it observes the heading.
void testMagnetometer()
{
  const Setup s;
  const auto onTimeOwner = std::make_unique<Nav>();
  Nav& onTime = *onTimeOwner;
  const auto lateOwner = std::make_unique<Nav>();
  Nav& late = *lateOwner;
  const auto spreadOwner = std::make_unique<Nav>();
  Nav& spread = *spreadOwner;
  for (Nav* nav : { &onTime, &late, &spread })
    check(nav->initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "mag: initialise");
  check(spread.setReplayBudget(4), "mag: budget");
  std::size_t next = 0;
  std::size_t nextLate = 0;
  for (std::size_t k = 1; k <= 200; ++k)
  {
    const double t = static_cast<double>(k) * kImuDt;
    while (next < 30 && magTime(next) <= t)
    {
      check(onTime.addMagnetometer(magTime(next), magAt(magTime(next))) == FusionStatus::kPending, "mag: pending");
      ++next;
    }
    onTime.addImu(imuAt(k));
    late.addImu(imuAt(k));
    spread.addImu(imuAt(k));
    while (nextLate < 30 && magTime(nextLate) + 0.1 <= t)
    {
      const double at = magTime(nextLate);
      check(late.addMagnetometer(at, magAt(at)) == FusionStatus::kApplied, "mag: late applied");
      check(spread.addMagnetometer(at, magAt(at)) == FusionStatus::kReplaying, "mag: late, spread");
      ++nextLate;
    }
  }
  check(!spread.replaying(), "mag: the spread replay caught up");
  check(onTime.counters().measurementsApplied == 30 && onTime.counters().rewinds == 0,
        "mag: thirty applied, no rewind");
  check(late.counters().rewinds == 30, "mag: one rewind each");
  check(maxStateDifference(onTime.filter(), late.filter()) == 0.0, "mag: late equals on time");
  check(maxStateDifference(onTime.filter(), spread.filter()) == 0.0, "mag: spread equals on time");

  // Heading in unaccelerated flight, where GNSS cannot see it: the handed-over heading is 5 degrees off.
  Setup level;
  GeodeticState g;
  g.position = { 36.019167 * kDeg, -75.674444 * kDeg, 3052.0 };
  g.yaw_rad = 5.0 * kDeg;
  InitialSigma sigma;
  sigma.attitude_rad = 5.0 * kDeg;
  sigma.magBias_ut = 0.1;
  level.x0 = stateFromGeodetic(level.frame, g, 0.0);
  level.P0 = initialCovarianceUpper(level.x0, sigma);
  const auto yawAfter = [&](bool useMag) {
    const auto navOwner = std::make_unique<Nav>();
    Nav& nav = *navOwner;
    check(nav.initialise(level.frame, level.qc, 0.0, level.x0, level.P0), "mag: initialise level");
    for (std::size_t k = 1; k <= 500; ++k)
    {
      const double t = static_cast<double>(k) * kImuDt;
      if (k % 10 == 0)
      {
        GnssReading fix;  // parked at the origin
        fix.position = g.position;
        fix.hasVelocity = true;
        fix.horizontalSigma_m = 1.5;
        fix.verticalSigma_m = 3.0;
        fix.speedSigma_m_s = 0.1;
        (void)nav.addGnss(t, fix);
      }
      if (useMag && k % 2 == 0)
      {
        MagReading m;  // heading north, level: the body axes are the NED ones
        m.field_ut = { 21.0F, -4.2F, 43.5F };
        m.reference_ned_ut = { 21.0, -4.2, 43.5 };
        (void)nav.addMagnetometer(t, m);
      }
      ImuReading r;
      r.t_s = t;
      // At rest on the Earth: its rate and the support force, in NED.
      const double w = wgs84::kRotationRate_rad_s;
      r.gyro_rad_s = { static_cast<float>(w * std::cos(g.position.lat_rad)),
                       0.0F,
                       static_cast<float>(-w * std::sin(g.position.lat_rad)) };
      r.accel_m_s2 = { 0.0F, 0.0F, -9.789F };
      nav.addImu(r);
    }
    return geodeticFromState(nav.frame(), nav.filter().state(), nav.time()).yaw_rad / kDeg;
  };
  const double without = yawAfter(false);
  const double with = yawAfter(true);
  if (std::fabs(without) <= 4.0 || std::fabs(with) >= 0.5)
    std::println(stderr, "yaw after 5 s: {:.3f} deg without the magnetometer, {:.3f} with", without, with);
  check(std::fabs(without) > 4.0, "mag: without it the heading error stays");
  check(std::fabs(with) < 0.5, "mag: with it the heading converges");

  // The gate and the health account know the sensor.
  GateConfig gate;
  gate.nisLimit[static_cast<std::size_t>(MeasurementKind::kMagnetometer)] = 16.27F;
  gate.unhealthyAfter = 1;
  const auto gatedOwner = std::make_unique<Nav>();
  Nav& gated = *gatedOwner;
  gated.setGate(gate);
  check(gated.initialise(level.frame, level.qc, 0.0, level.x0, level.P0), "mag: initialise gated");
  MagReading magnet;
  magnet.field_ut = { 300.0F, 0.0F, 0.0F };
  magnet.reference_ned_ut = { 21.0, -4.2, 43.5 };
  (void)gated.addMagnetometer(0.005, magnet);
  gated.addImu(imuAt(1));
  hemerion::fault::FaultRegistry registry;
  check(registerNavigationFaults(registry) == hemerion::fault::FaultRegistryError::kNone, "mag: faults registered");
  updateNavigationFaults(gated, registry);
  check(gated.counters().measurementsGated == 1 && registry.is_active(kFaultMagnetometerUnhealthy),
        "mag: a magnet nearby is gated and reported");
}

/// The estimate is valid once GNSS has aided the filter for long enough, and not before: a barometer does not count,
/// a gap in the fixes does not count, a late fix counts as an on-time one, and losing GNSS later changes nothing.
void testValidity()
{
  const Setup s;
  const auto unused = std::make_unique<Nav>();
  check(unused->validity() == NavigationValidity::kNotStarted, "valid: not started");
  check(!unused->setAlignmentTime(-1.0) && !unused->setAlignmentTime(std::nan("")), "valid: bad times refused");

  hemerion::fault::FaultRegistry registry;
  check(registerNavigationFaults(registry) == hemerion::fault::FaultRegistryError::kNone, "valid: faults registered");
  const auto owner = std::make_unique<Nav>();
  Nav& nav = *owner;
  check(nav.setAlignmentTime(0.5), "valid: alignment time");
  check(nav.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "valid: initialise");
  nav.addImu(imuAt(0));

  // Barometer only: it never becomes valid, and the registry says so.
  std::size_t k = 1;
  const auto flyTo = [&](double t) {
    for (; static_cast<double>(k) * kImuDt <= t + 1e-9; ++k)
    {
      if (k % 5 == 0)
        (void)nav.addBarometer(static_cast<double>(k) * kImuDt, 69680.0, 1.0F);
      nav.addImu(imuAt(k));
    }
  };
  flyTo(1.0);
  updateNavigationFaults(nav, registry);
  check(nav.counters().measurementsApplied > 0 && nav.aidedTime() == 0.0, "valid: the barometer aligns nothing");
  check(nav.validity() == NavigationValidity::kAligning && registry.is_active(kFaultNavigationNotValid),
        "valid: aligning without GNSS");

  // Fixes 0.1 s apart, each delivered 20 ms late: 0.5 s of them is the sixth.
  for (int i = 0; i < 6; ++i)
  {
    check(nav.validity() == NavigationValidity::kAligning, "valid: not before the time is up");
    const double t = 1.1 + 0.1 * i;
    flyTo(t + 0.02);
    check(nav.addGnss(t, fixAt(t)) == FusionStatus::kApplied, "valid: late fix applied");
  }
  updateNavigationFaults(nav, registry);
  check(std::fabs(nav.aidedTime() - 0.5) < 1e-9, "valid: aided time");
  check(nav.validity() == NavigationValidity::kValid && !registry.is_active(kFaultNavigationNotValid),
        "valid: aligned, fault cleared");
  flyTo(4.0);
  check(nav.validity() == NavigationValidity::kValid, "valid: stays so without GNSS");

  // Two fixes far apart do not align: the gap counts as one second at most.
  const auto gapOwner = std::make_unique<Nav>();
  Nav& gap = *gapOwner;
  check(gap.setAlignmentTime(1.5), "valid: alignment time of the gap");
  check(gap.initialise(s.frame, s.qc, 0.0, s.x0, s.P0), "valid: initialise the gap");
  gap.addImu(imuAt(0));
  for (std::size_t j = 1; static_cast<double>(j) * kImuDt <= 3.0; ++j)
  {
    const double t = static_cast<double>(j) * kImuDt;
    if (j == 10 || t + kImuDt > 3.0)
      (void)gap.addGnss(t, fixAt(t));
    gap.addImu(imuAt(j));
  }
  check(gap.counters().measurementsApplied == 4 && gap.aidedTime() == kLongestAidedGap_s, "valid: a gap is capped");
  check(gap.validity() == NavigationValidity::kAligning, "valid: a gap does not align");
}

int main()
{
  testValidity();
  testMagnetometer();
  testDelayedEqualsOnTime();
  testOrderMatchesManualSequence();
  testWindowAndRefusals();
  testGate();
  testSpreadReplay();
  std::println("{} failures", fails());
  return fails() == 0 ? 0 : 1;
}
