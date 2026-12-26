// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file main.cpp
/// @brief Execution time and stack of the navigation filter on the target (TODO-sensor-fusion.md, step 11).
///
/// One FreeRTOS task feeds NavigationFilter the rates the firmware will have -- IMU 250 Hz, barometer 50 Hz, GNSS
/// 10 Hz -- as fast as it can, and times every 4 ms step with the core's cycle counter. A step is everything the
/// estimator task does between two IMU samples: hand over the measurements that arrived, then addImu(). The run is
/// repeated for several GNSS latencies, because a late fix makes the filter rewind and replay.
/// The replay is spread over steps (NavigationFilter::setReplayBudget); a step that continues one is `replay`. Results
/// go to USART3 (the ST-LINK VCP, 115200 baud), once per latency and kind of step:
///
///     TIMING latency_ms=100 step=gnss n=30 min=... mean=... max=... cycles
///     STACK used=... bytes
///     TIMING done
///
/// On the board the figures are cycles of the 480 MHz core, caches on. Under Renode the counter follows instructions,
/// not cycles; scripts/run_gnc_timing.py says so in its output.
///
/// The interrupt load is the 1 ms tick alone. The largest step includes it.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <numbers>

#include "FreeRTOS.h"
#include "task.h"

#include "stm32h7xx.h"

#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/navigation_filter.h"
#include "hemerion/hal/board.h"
#include "hemerion/hal/uart.h"

namespace
{

using namespace hemerion::gnc;

constexpr uint8_t kUartInstance = 3;
constexpr uint32_t kUartBaudRate = 115200;
constexpr uint32_t kStackWords = 8192;
constexpr double kDeg = std::numbers::pi / 180.0;

constexpr double kStep_s = 0.004;
constexpr std::uint32_t kBaroSteps = 5;
constexpr std::uint32_t kGnssSteps = 25;
constexpr std::uint32_t kSteps = 1000;  ///< 4 s of flight per latency
constexpr std::uint32_t kWarmup = 250;  ///< not timed: the history fills and the covariance settles
constexpr std::uint32_t kLatencySteps[] = { 0, 10, 25, 50 };

using Nav = NavigationFilter<HEMERION_GNC_TIMING_HISTORY, 64, 32>;
Nav nav;  ///< static: far too large for a task stack

/// What happened in a step, the most expensive event first. `gnss` is the step in which the fix arrives.
enum Kind : std::size_t
{
  kGnss,
  kReplay,
  kBaro,
  kMag,
  kImuOnly,
  kKinds
};
constexpr const char* kNames[kKinds] = { "gnss", "replay", "baro", "mag", "imu" };

struct Statistics
{
  std::uint32_t n = 0;
  std::uint32_t min = UINT32_MAX;
  std::uint32_t max = 0;
  std::uint64_t sum = 0;

  void add(std::uint32_t cycles)
  {
    ++n;
    sum += cycles;
    min = cycles < min ? cycles : min;
    max = cycles > max ? cycles : max;
  }
};

void println(const char* message)
{
  hal_uart_write(kUartInstance, reinterpret_cast<const uint8_t*>(message), std::strlen(message));
  hal_uart_write(kUartInstance, reinterpret_cast<const uint8_t*>("\r\n"), 2);
}

void start_cycle_counter()
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;  // the M7's DWT is locked after reset
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

ImuReading imu_at(double t)
{
  ImuReading r;
  r.t_s = t;
  const auto w = static_cast<float>(1e-3 * (t - static_cast<double>(static_cast<int>(t))));
  r.gyro_rad_s = { w, 2e-3F, 1e-2F + w };
  r.accel_m_s2 = { 0.05F + w, -0.02F, -9.79F - w };
  return r;
}

GnssReading fix_at(double t)
{
  GnssReading f;
  f.position = { (36.019167 + (150.0 * t / 111000.0)) * kDeg, -75.674444 * kDeg, 3052.0 };
  f.v_ned = { 150.3, 0.2, -0.1 };
  f.hasVelocity = true;
  f.horizontalSigma_m = 1.5;
  f.verticalSigma_m = 3.0;
  f.speedSigma_m_s = 0.2;
  return f;
}

MagReading mag_at(double t)
{
  MagReading m;
  const auto w = static_cast<float>(0.2 * (t - static_cast<double>(static_cast<int>(t))));
  m.field_ut = { 21.4F + w, -4.0F, 43.1F - w };
  m.reference_ned_ut = { 21.0, -4.2, 43.5 };
  return m;
}

bool start_filter()
{
  const LciFrame frame = LciFrame::fromGeodetic({ 36.019167 * kDeg, -75.674444 * kDeg, 3052.0 }, 0.0);
  const etl::array<double, kNoiseDim> qc = processNoiseDiagonal({});
  GeodeticState g;
  g.position = { 36.019167 * kDeg, -75.674444 * kDeg, 3052.0 };
  g.v_ned = { 150.0, 0.0, 0.0 };
  const SquareRootFilter::State x0 = stateFromGeodetic(frame, g, 0.0);
  return nav.initialise(frame, qc, 0.0, x0, initialCovarianceUpper(x0, InitialSigma{}));
}

void run(std::uint32_t latency_steps)
{
  if (!nav.setReplayBudget(HEMERION_GNC_TIMING_REPLAY) || !start_filter())
  {
    println("TIMING failed: the filter did not start");
    return;
  }
  Statistics statistics[kKinds];
  for (std::uint32_t k = 1; k <= kSteps; ++k)
  {
    const double t = static_cast<double>(k) * kStep_s;
    const bool gnss = k > latency_steps + 1 && (k - 1 - latency_steps) % kGnssSteps == 0;
    const bool baro = k % kBaroSteps == 0;
    const bool mag = k % kBaroSteps == 2;  // 50 Hz too, in a step of its own
    const ImuReading imu = imu_at(t);
    const MagReading field = mag_at(t);
    const double fix_time = static_cast<double>(k - 1 - (gnss ? latency_steps : 0U)) * kStep_s;
    const GnssReading fix = fix_at(fix_time);

    const bool replay = nav.replaying();
    const std::uint32_t begin = DWT->CYCCNT;
    if (gnss)
    {
      (void)nav.addGnss(fix_time, fix);
    }
    if (baro)
    {
      (void)nav.addBarometer(t, 69680.0, 1.0F);
    }
    if (mag)
    {
      (void)nav.addMagnetometer(t, field);
    }
    nav.addImu(imu);
    nav.clearAppliedUpdates();
    const std::uint32_t cycles = DWT->CYCCNT - begin;

    if (k > kWarmup)
    {
      statistics[gnss ? kGnss : (replay ? kReplay : (baro ? kBaro : (mag ? kMag : kImuOnly)))].add(cycles);
    }
  }
  char line[128];
  for (std::size_t i = 0; i < kKinds; ++i)
  {
    const Statistics& s = statistics[i];
    std::snprintf(line,
                  sizeof(line),
                  "TIMING latency_ms=%lu step=%s n=%lu min=%lu mean=%lu max=%lu cycles",
                  static_cast<unsigned long>(latency_steps * 4U),
                  kNames[i],
                  static_cast<unsigned long>(s.n),
                  static_cast<unsigned long>(s.min),
                  static_cast<unsigned long>(s.n > 0 ? s.sum / s.n : 0U),
                  static_cast<unsigned long>(s.max));
    println(line);
  }
  const NavigationCounters& c = nav.counters();
  std::snprintf(line,
                sizeof(line),
                "CHECK latency_ms=%lu applied=%lu rejected=%lu too_old=%lu predict_failures=%lu",
                static_cast<unsigned long>(latency_steps * 4U),
                static_cast<unsigned long>(c.measurementsApplied),
                static_cast<unsigned long>(c.measurementsRejected),
                static_cast<unsigned long>(c.measurementsTooOld),
                static_cast<unsigned long>(c.predictFailures));
  println(line);
}

void timing_task(void* /*pvParameters*/)
{
  start_cycle_counter();
  char line[96];
  std::snprintf(line,
                sizeof(line),
                "TIMING start core_hz=%lu history=%u replay=%u filter_bytes=%u",
                static_cast<unsigned long>(SystemCoreClock),
                static_cast<unsigned>(HEMERION_GNC_TIMING_HISTORY),
                static_cast<unsigned>(HEMERION_GNC_TIMING_REPLAY),
                static_cast<unsigned>(sizeof(nav)));
  println(line);
  for (const std::uint32_t latency : kLatencySteps)
  {
    if (latency + 2 < HEMERION_GNC_TIMING_HISTORY)
    {
      run(latency);
    }
  }
  const std::uint32_t unused = uxTaskGetStackHighWaterMark(nullptr);
  std::snprintf(line, sizeof(line), "STACK used=%lu bytes", static_cast<unsigned long>((kStackWords - unused) * 4U));
  println(line);
  println("TIMING done");
  vTaskSuspend(nullptr);
}

}  // namespace

int main()
{
  hal_board_init();
  hal_uart_init(kUartInstance, kUartBaudRate);
  if (xTaskCreate(timing_task, "timing", kStackWords, nullptr, tskIDLE_PRIORITY + 1, nullptr) != pdPASS)
  {
    println("TIMING failed: no memory for the task");
  }
  vTaskStartScheduler();
  for (;;)
  {
  }
}
