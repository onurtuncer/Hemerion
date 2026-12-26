// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file fmu_main.cpp
/// @brief IMU hardware simulator, exported as an FMI Co-Simulation FMU.
///
/// This FMU carries no sensor data on FMI output variables -- its effect is a
/// **SPI side channel**. (Its outputs are diagnostics the silicon cannot offer:
/// the error terms this instance drew and is carrying, so a filter's bias
/// states can be scored against what the part actually did -- see the end of
/// the constructor.) Each step turns the current body-frame truth inputs (specific
/// force + angular rate) into noisy raw register counts (ImuNoiseModel),
/// encodes them as Hemerion IMU raw-sample frames (ImuPacketEmitter), and
/// pushes them into the simulated part's sample FIFO (ImuSpiSlave). A
/// controller -- the host flight computer in examples/rocket_gps_ecos, or
/// emulated firmware under Renode -- then reads them out the way it would read
/// a real part: sample the data-ready line, read STATUS/FIFO_COUNT, burst the
/// FIFO port. The bytes it recovers are exactly the bytes ImuPacketEmitter
/// produced, so the unmodified on-target ImuPacketParser +
/// convert_raw_to_si() decode them as they would bytes from physical silicon.
///
/// Three things have to be true for that, and each belongs somewhere
/// different -- this file is only the third:
///
/// * **the datasheet** -- register map, sample FIFO, shift register:
///   ImuSpiSlave (imu_spi_slave.h), which knows nothing about how bytes reach
///   it and is unit-tested against the real on-target driver with no
///   transport in the picture;
/// * **the board** -- which bus the part sits on, when it comes up and goes
///   down, how the data-ready line is driven: SpiPeripheralEndpoint
///   (sim/spi_shm), sensor-agnostic and shared by any FMU that models an SPI
///   part;
/// * **the part number** -- which device model on which bus, plus the FMI
///   variables and the physics feeding it. That is all this file does.
///
/// The bus name defaults to `hemerion_imu_spi` and is overridable through
/// HEMERION_IMU_FMU_SPI_BUS, matching how the other sensor FMUs take their UDP
/// destination from the environment (no FMI String-typed variables,
/// retargetable without repackaging the archive).
///
/// Unlike the 10 Hz GPS FMU, a real IMU samples much faster than a
/// co-simulation communication step, so the `sample_rate_hz` parameter
/// (default 250 Hz) makes each step buffer round(step * rate) frames. The
/// truth inputs are zero-order-held across the step (the master only
/// exchanges variables at communication points), so the sub-step samples
/// differ in noise draw and timestamp only -- the honest equivalent of
/// oversampling a plant that is itself only resolved at the communication
/// rate.
///
/// **When the stream starts, in simulation time.** The controller's bring-up
/// writes CONTROL with the FIFO-reset bit, which empties whatever the part had
/// buffered. The controller is a separate process on the wall clock, so if the
/// master was already stepping, how many samples that reset threw away
/// depended on wall-clock timing, not on the seed (Linux CI, 2026-11-20: the
/// t = 0.01 s sample was in some runs of a seed and not in others).
/// `bring_up_timeout_s` holds the first step (PartBringUpGate,
/// part_bring_up.h) until CONTROL has been written, so the stream starts with
/// the first sample after t = 0 every time. `ready_at_start` says whether that
/// happened. 0 (the default) does not hold.
///
/// All the FMI plumbing -- entry points, variable marshalling, GUID handling
/// and modelDescription.xml generation -- belongs to the vendored fmu4cpp
/// export layer (vendor/fmu4cpp). This file only registers the variables and
/// implements do_step(); see cmake/generate_fmu.cmake for how the two halves
/// are compiled and packaged into an .fmu archive.

#include "Hemerion/part_bring_up.h"
#include "Hemerion/sensor_clock.h"
#include "Hemerion/imu/fmu/imu_noise_model.h"
#include "Hemerion/imu/fmu/imu_packet_emitter.h"
#include "Hemerion/imu/fmu/imu_spi_slave.h"

#include <hemerion/sim/spi_shm/spi_peripheral_endpoint.h>

#include <fmu4cpp/fmu_base.hpp>
#include <fmu4cpp/fmu_except.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>
#include <string>
#include <thread>

namespace hemerion::sensors::imu::fmu
{

namespace
{

/// The error model's own defaults, so modelDescription.xml's start values and the model cannot
/// drift apart: both read this.
/// The FMU's defaults: the error model's own, with the white noise given as densities so that it does not change with
/// the sample rate (ADR-0001). At 100 Hz they are the 0.05 m/s^2 and 0.002 rad/s per sample used before 2026-12-24.
constexpr ImuNoiseConfig default_noise()
{
  ImuNoiseConfig config;
  config.accel_noise_density_mps2_sqrt_hz = 5e-3F;
  config.gyro_noise_density_rad_s_sqrt_hz = 2e-4F;
  return config;
}
constexpr ImuNoiseConfig kDefaultNoise = default_noise();

using fmu4cpp::causality_t;
using fmu4cpp::initial_t;
using fmu4cpp::variability_t;

constexpr double kDefaultSampleRateHz = 250.0;

/// How long terminate() lets a controller finish draining the sample FIFO.
/// Long enough for a poll cycle of any sane controller, short enough that a
/// scripted co-simulation never appears to hang on teardown.
constexpr auto kDrainTimeout = std::chrono::seconds(2);

/// Where this part sits: the bus it creates, and the environment variable a
/// launch script can retarget it with.
const sim::spi_shm::SpiPeripheralConfig kSpiBus{ "hemerion_imu_spi", "HEMERION_IMU_FMU_SPI_BUS" };

}  // namespace

/// @brief Co-simulation slave turning body-frame truth into raw IMU register
/// frames a controller reads over a simulated SPI bus.
class ImuSimulatorFmu final : public fmu4cpp::fmu_base
{
public:
  FMU4CPP_CTOR(ImuSimulatorFmu)
  {
    // True specific force in the body frame (what an ideal accelerometer triad would read): the sum of all
    // non-gravitational forces divided by vehicle mass. For a 6-DoF plant that reports thrust, aero force and mass
    // rather than specific force directly, the co-simulation host computes f = (F_thrust + F_aero) / m -- see
    // examples/rocket_gps_ecos/cosim_host_main.cpp.
    register_real("f_x_mps2", &truth_.specific_force_x_mps2)
        .setCausality(causality_t::INPUT)
        .setDescription("True specific force, body X (nose) [m/s^2]");
    register_real("f_y_mps2", &truth_.specific_force_y_mps2)
        .setCausality(causality_t::INPUT)
        .setDescription("True specific force, body Y [m/s^2]");
    register_real("f_z_mps2", &truth_.specific_force_z_mps2)
        .setCausality(causality_t::INPUT)
        .setDescription("True specific force, body Z [m/s^2]");

    // True body angular rates p/q/r, matching a 6-DoF plant's gyroscopic outputs.
    register_real("p_rad_s", &truth_.angular_rate_x_rad_s)
        .setCausality(causality_t::INPUT)
        .setDescription("True body roll rate p [rad/s]");
    register_real("q_rad_s", &truth_.angular_rate_y_rad_s)
        .setCausality(causality_t::INPUT)
        .setDescription("True body pitch rate q [rad/s]");
    register_real("r_rad_s", &truth_.angular_rate_z_rad_s)
        .setCausality(causality_t::INPUT)
        .setDescription("True body yaw rate r [rad/s]");

    register_real("sample_rate_hz", &sample_rate_hz_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::TUNABLE)
        .setDescription("Sensor output data rate [Hz]; each step buffers round(step * rate) samples, at least one");
    // The error model, as fixed parameters: a part's noise does not change in flight, so these are read
    // once in exit_initialisation_mode() and the model is rebuilt from them. Start values are the model's
    // own defaults, so a master that sets none of them gets the part this FMU has always been.
    register_integer("seed", &seed_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Error-model RNG seed; 0 draws a nondeterministic one, any other value makes the "
                        "run reproducible");
    register_real("clock_skew_sigma_ppm", &clock_skew_sigma_ppm_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Oscillator rate error, 1-sigma, drawn once per run [ppm]. It accumulates, so it slides this "
                        "part's stream against the other sensors' over a long flight, which is what a filter fusing "
                        "them has to be robust to");
    register_real("clock_jitter_sigma_s", &clock_jitter_sigma_s_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Per-sample timestamp jitter, 1-sigma [s]. No memory, so unlike skew it does not accumulate: "
                        "it is the gap between when a sample was taken and when the part says it was");
    register_real("accel_noise_mps2", &accel_noise_mps2_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Accelerometer white noise, 1-sigma per axis [m/s^2]");
    register_real("gyro_noise_rad_s", &gyro_noise_rad_s_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Gyroscope white noise, 1-sigma per axis [rad/s]");
    register_real("accel_bias_sigma_mps2", &accel_bias_sigma_mps2_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Accelerometer turn-on bias 1-sigma per axis, drawn once per run [m/s^2]");
    register_real("gyro_bias_sigma_rad_s", &gyro_bias_sigma_rad_s_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Gyroscope turn-on bias 1-sigma per axis, drawn once per run [rad/s]");
    register_real("accel_bias_walk_mps2_sqrt_s", &accel_bias_walk_mps2_sqrt_s_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Accelerometer bias random walk [m/s^2 per sqrt(s)]; 0 leaves the turn-on bias constant");
    register_real("gyro_bias_walk_rad_s_sqrt_s", &gyro_bias_walk_rad_s_sqrt_s_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Gyroscope bias random walk [rad/s per sqrt(s)]; a 10 deg/h/sqrt(h) part is about 8.1e-6");
    register_real("accel_scale_sigma", &accel_scale_sigma_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Accelerometer scale-factor error, 1-sigma per axis, drawn once per run [fraction]");
    register_real("gyro_scale_sigma", &gyro_scale_sigma_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Gyroscope scale-factor error, 1-sigma per axis, drawn once per run [fraction]");
    register_real("misalignment_sigma_rad", &misalignment_sigma_rad_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Axis misalignment, 1-sigma per angle, drawn once per run [rad]; 0.001 is about 0.06 deg");
    register_real("accel_lsb_per_g", &accel_lsb_per_g_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Accelerometer register sensitivity [LSB per g]; the consuming driver must convert with the "
                        "same value, exactly as on real silicon -- scale is not part of the wire format");
    register_real("gyro_lsb_per_dps", &gyro_lsb_per_dps_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Gyroscope register sensitivity [LSB per degree/s]; the consuming driver must convert with the "
                        "same value");
    // Registered last so every earlier value reference keeps the number it had before these existed.
    register_real("accel_noise_density_mps2_sqrt_hz", &accel_noise_density_mps2_sqrt_hz_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Accelerometer white noise density [m/s^2 per sqrt(Hz)]; nonzero replaces accel_noise_mps2 "
                        "with density / sqrt(sample period), so the noise stays the same physics at any "
                        "sample_rate_hz. 0 keeps the per-sample sigma");
    register_real("gyro_noise_density_rad_s_sqrt_hz", &gyro_noise_density_rad_s_sqrt_hz_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Gyroscope white noise density, the angle random walk [rad/s per sqrt(Hz)]; nonzero replaces "
                        "gyro_noise_rad_s the same way. 1 deg/sqrt(h) is about 2.9e-4");

    // Diagnostics, not sensor data: the error terms this instance drew and is
    // carrying. A replay can compute bias-state consistency (NEES) only
    // against what the part actually did, and the sigmas above say what it
    // *might* do. Each axis reads
    //   measured = scale * ((I + skew(misalignment)) * truth) + bias + noise,
    // so these are exactly the terms of that equation. The biases walk, so
    // they are continuous and read after each step (the value the step's last
    // sample used); the rest are drawn once, when initialisation mode is
    // exited. Nothing on the SPI side changes, and the defaults' sample stream
    // is bit-identical: reading a term draws nothing. Registered last so every
    // earlier value reference keeps the number it had before these existed.
    constexpr std::array<const char*, 3> kAxes{ "x", "y", "z" };
    const auto diagnostic = [this](const std::string& name,
                                   const std::function<double()>& getter,
                                   variability_t variability,
                                   const std::string& description) {
      register_real(name, getter)
          .setCausality(causality_t::OUTPUT)
          .setVariability(variability)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    for (std::size_t i = 0; i < kAxes.size(); ++i)
    {
      diagnostic(
          std::string("accel_bias_") + kAxes[i] + "_mps2",
          [this, i] { return static_cast<double>(noise_model_.accel_bias_mps2()[i]); },
          variability_t::CONTINUOUS,
          "Accelerometer bias this axis currently carries, turn-on plus random walk [m/s^2]");
    }
    for (std::size_t i = 0; i < kAxes.size(); ++i)
    {
      diagnostic(
          std::string("gyro_bias_") + kAxes[i] + "_rad_s",
          [this, i] { return static_cast<double>(noise_model_.gyro_bias_rad_s()[i]); },
          variability_t::CONTINUOUS,
          "Gyroscope bias this axis currently carries, turn-on plus random walk [rad/s]");
    }
    for (std::size_t i = 0; i < kAxes.size(); ++i)
    {
      diagnostic(
          std::string("accel_scale_error_") + kAxes[i],
          [this, i] { return static_cast<double>(noise_model_.accel_scale()[i]) - 1.0; },
          variability_t::DISCRETE,
          "Accelerometer scale-factor error this axis was drawn with [fraction]; 0.003 reads 0.3 % high");
    }
    for (std::size_t i = 0; i < kAxes.size(); ++i)
    {
      diagnostic(
          std::string("gyro_scale_error_") + kAxes[i],
          [this, i] { return static_cast<double>(noise_model_.gyro_scale()[i]) - 1.0; },
          variability_t::DISCRETE,
          "Gyroscope scale-factor error this axis was drawn with [fraction]");
    }
    for (std::size_t i = 0; i < kAxes.size(); ++i)
    {
      diagnostic(
          std::string("accel_misalignment_") + kAxes[i] + "_rad",
          [this, i] { return static_cast<double>(noise_model_.accel_misalignment_rad()[i]); },
          variability_t::DISCRETE,
          "Accelerometer triad misalignment angle about this axis [rad]; the triad reads (I + skew(angles)) "
          "times the truth, before scale");
    }
    for (std::size_t i = 0; i < kAxes.size(); ++i)
    {
      diagnostic(
          std::string("gyro_misalignment_") + kAxes[i] + "_rad",
          [this, i] { return static_cast<double>(noise_model_.gyro_misalignment_rad()[i]); },
          variability_t::DISCRETE,
          "Gyroscope triad misalignment angle about this axis [rad]");
    }

    // When simulation time may start: see the file comment. Registered after every earlier variable so their
    // value references keep their numbers.
    register_real("bring_up_timeout_s", &bring_up_timeout_s_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Wall-clock time the first step waits for a controller to write CONTROL (its bring-up, which "
                        "empties the FIFO), so no sample is buffered before it and the stream depends on simulation "
                        "time and the seed only [s]; 0 does not wait");
    register_integer("ready_at_start", &ready_at_start_)
        .setCausality(causality_t::OUTPUT)
        .setVariability(variability_t::DISCRETE)
        .setInitial(initial_t::CALCULATED)
        .setDescription("1 if a controller had brought the part up when simulation time started, else 0");
  }

  /// Brings the simulated part up on its bus. Deliberately not done in the
  /// constructor: the build-time modelDescription.xml generator instantiates
  /// the model purely to enumerate its variables, and that must not create
  /// shared-memory objects or spawn threads.
  void exit_initialisation_mode() override
  {
    apply_noise_config();
    gate_.arm(bring_up_timeout_s_);
    if (!endpoint_.attach())
    {
      throw fmu4cpp::fatal_error("[hemerion_imu_fmu] Unable to create the SPI bus '" + endpoint_.bus_name() +
                                 "' (already in use by another run?)");
    }
    debugLog(fmiOK, "[hemerion_imu_fmu] SPI peripheral ready on bus '" + endpoint_.bus_name() + "'");
  }

  /// Powers the part down -- but not out from under a controller that is
  /// still reading it. A real part keeps answering chip select until the board
  /// loses power, so the sample stream should end where the simulation does,
  /// not wherever the controller's last poll happened to land. Bounded, and
  /// abandoned immediately if nobody is left on the bus.
  void terminate() override
  {
    const auto deadline = std::chrono::steady_clock::now() + kDrainTimeout;
    while (slave_.fifo_used() > 0 && endpoint_.controller_attached() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    endpoint_.detach();
  }

  /// fmi2Reset equivalent. The turn-on biases ImuNoiseModel drew at
  /// construction are kept: they model this instance's physical part, which a
  /// reset does not swap out.
  void reset() override
  {
    seed_ = 0;
    clock_skew_sigma_ppm_ = 0.0;
    clock_jitter_sigma_s_ = 0.0;
    accel_noise_mps2_ = kDefaultNoise.accel_noise_mps2;
    gyro_noise_rad_s_ = kDefaultNoise.gyro_noise_rad_s;
    accel_noise_density_mps2_sqrt_hz_ = kDefaultNoise.accel_noise_density_mps2_sqrt_hz;
    gyro_noise_density_rad_s_sqrt_hz_ = kDefaultNoise.gyro_noise_density_rad_s_sqrt_hz;
    accel_bias_sigma_mps2_ = kDefaultNoise.accel_bias_sigma_mps2;
    gyro_bias_sigma_rad_s_ = kDefaultNoise.gyro_bias_sigma_rad_s;
    accel_bias_walk_mps2_sqrt_s_ = kDefaultNoise.accel_bias_walk_mps2_sqrt_s;
    gyro_bias_walk_rad_s_sqrt_s_ = kDefaultNoise.gyro_bias_walk_rad_s_sqrt_s;
    accel_scale_sigma_ = kDefaultNoise.accel_scale_sigma;
    gyro_scale_sigma_ = kDefaultNoise.gyro_scale_sigma;
    misalignment_sigma_rad_ = kDefaultNoise.misalignment_sigma_rad;
    accel_lsb_per_g_ = kDefaultNoise.scale.accel_lsb_per_g;
    gyro_lsb_per_dps_ = kDefaultNoise.scale.gyro_lsb_per_dps;
    truth_ = ImuTruthSample{};
    sample_rate_hz_ = kDefaultSampleRateHz;
    bring_up_timeout_s_ = 0.0;
    ready_at_start_ = 0;
    slave_.reset();
    reported_overflow_ = false;
    endpoint_.detach();
  }

protected:
  bool do_step(double dt) override
  {
    if (!endpoint_.attached())
    {
      throw fmu4cpp::fatal_error("[hemerion_imu_fmu] Stepped before initialisation mode was exited");
    }

    // The first step holds until the controller has brought the part up, so
    // its FIFO reset lands before the first sample rather than after
    // however many steps the wall clock let through.
    if (gate_.outcome() == PartBringUpGate::Outcome::kPending)
    {
      gate_.hold([this] { return slave_.configured(); });
      ready_at_start_ = gate_.ready_at_start() ? 1 : 0;
      if (gate_.outcome() == PartBringUpGate::Outcome::kTimedOut)
      {
        debugLog(fmiWarning,
                 "[hemerion_imu_fmu] No controller wrote CONTROL within bring_up_timeout_s; simulation time starts "
                 "anyway, and its FIFO reset may now discard samples");
      }
    }

    // Truth is zero-order-held over the step; latch one sample per sensor
    // sample period that elapses within it, each with a fresh noise draw and
    // its own timestamp.
    const long samples = std::lround(dt * sample_rate_hz_);
    const long count = (samples > 0) ? samples : 1;
    const double sample_period_s = dt / static_cast<double>(count);
    // The period actually emitted, not 1 / sample_rate_hz: rounding the count
    // can make them differ, and the density must hold at the real one.
    noise_model_.set_sample_period_s(sample_period_s);

    for (long k = 1; k <= count; ++k)
    {
      const double sample_time_s = currentTime() + static_cast<double>(k) * sample_period_s;
      truth_.timestamp_us = clock_.stamp(sample_time_s, clock_rng_);
      const ImuPacketEmitter::Frame frame = ImuPacketEmitter::encode_raw_sample(noise_model_.apply(truth_));
      if (!slave_.push_frame(frame.data(), frame.size()) && !reported_overflow_)
      {
        // A controller too slow to drain the FIFO loses samples, exactly as it
        // would on the real part -- that is a property of the system under
        // test, not a simulation error, so warn once and keep stepping rather
        // than returning false (which fmu4cpp maps to "discard this step and
        // terminate"). The sticky STATUS bit tells the controller too.
        debugLog(fmiWarning, "[hemerion_imu_fmu] Sample FIFO full -- the controller is not draining it fast enough");
        reported_overflow_ = true;
      }
    }

    // Data-ready is a level, so it is re-driven every step rather than pulsed:
    // it stays asserted for as long as the FIFO holds a sample.
    endpoint_.publish_data_ready(slave_.data_ready());
    return true;
  }

private:
  /// Rebuilds the error model from the fixed parameters, once per initialisation, so a seeded run is
  /// reproducible from its first step and a reset-and-reinitialise repeats it.
  void apply_noise_config()
  {
    ImuNoiseConfig config;
    config.accel_noise_mps2 = static_cast<float>(accel_noise_mps2_);
    config.gyro_noise_rad_s = static_cast<float>(gyro_noise_rad_s_);
    config.accel_noise_density_mps2_sqrt_hz = static_cast<float>(accel_noise_density_mps2_sqrt_hz_);
    config.gyro_noise_density_rad_s_sqrt_hz = static_cast<float>(gyro_noise_density_rad_s_sqrt_hz_);
    config.accel_bias_sigma_mps2 = static_cast<float>(accel_bias_sigma_mps2_);
    config.gyro_bias_sigma_rad_s = static_cast<float>(gyro_bias_sigma_rad_s_);
    config.accel_bias_walk_mps2_sqrt_s = static_cast<float>(accel_bias_walk_mps2_sqrt_s_);
    config.gyro_bias_walk_rad_s_sqrt_s = static_cast<float>(gyro_bias_walk_rad_s_sqrt_s_);
    config.accel_scale_sigma = static_cast<float>(accel_scale_sigma_);
    config.gyro_scale_sigma = static_cast<float>(gyro_scale_sigma_);
    config.misalignment_sigma_rad = static_cast<float>(misalignment_sigma_rad_);
    config.scale.accel_lsb_per_g = static_cast<float>(accel_lsb_per_g_);
    config.scale.gyro_lsb_per_dps = static_cast<float>(gyro_lsb_per_dps_);
    noise_model_ = (seed_ == 0) ? ImuNoiseModel(config) : ImuNoiseModel(config, static_cast<std::uint64_t>(seed_));
    // The part's own clock. Seeded from the same number so one seed
    // determines the whole instrument, but from its own stream, so turning
    // the clock on does not move the error draws.
    clock_rng_.seed((seed_ == 0) ? std::random_device{}() : static_cast<std::uint64_t>(seed_) ^ 0x5DEECE66DULL);
    clock_ = SensorClock(
        SensorClockConfig{ static_cast<float>(clock_skew_sigma_ppm_), static_cast<float>(clock_jitter_sigma_s_) },
        clock_rng_);
  }

  // Error-model parameters, FMI-typed and narrowed once in apply_noise_config().
  int seed_ = 0;
  double clock_skew_sigma_ppm_ = 0.0;
  double clock_jitter_sigma_s_ = 0.0;
  double accel_noise_mps2_ = kDefaultNoise.accel_noise_mps2;
  double gyro_noise_rad_s_ = kDefaultNoise.gyro_noise_rad_s;
  double accel_noise_density_mps2_sqrt_hz_ = kDefaultNoise.accel_noise_density_mps2_sqrt_hz;
  double gyro_noise_density_rad_s_sqrt_hz_ = kDefaultNoise.gyro_noise_density_rad_s_sqrt_hz;
  double accel_bias_sigma_mps2_ = kDefaultNoise.accel_bias_sigma_mps2;
  double gyro_bias_sigma_rad_s_ = kDefaultNoise.gyro_bias_sigma_rad_s;
  double accel_bias_walk_mps2_sqrt_s_ = kDefaultNoise.accel_bias_walk_mps2_sqrt_s;
  double gyro_bias_walk_rad_s_sqrt_s_ = kDefaultNoise.gyro_bias_walk_rad_s_sqrt_s;
  double accel_scale_sigma_ = kDefaultNoise.accel_scale_sigma;
  double gyro_scale_sigma_ = kDefaultNoise.gyro_scale_sigma;
  double misalignment_sigma_rad_ = kDefaultNoise.misalignment_sigma_rad;
  double accel_lsb_per_g_ = kDefaultNoise.scale.accel_lsb_per_g;
  double gyro_lsb_per_dps_ = kDefaultNoise.scale.gyro_lsb_per_dps;
  double bring_up_timeout_s_ = 0.0;
  int ready_at_start_ = 0;
  PartBringUpGate gate_;

  std::mt19937_64 clock_rng_{ 1 };
  SensorClock clock_{ SensorClockConfig{}, clock_rng_ };
  ImuNoiseModel noise_model_;
  ImuSpiSlave slave_;
  sim::spi_shm::SpiPeripheralEndpoint<ImuSpiSlave> endpoint_{ slave_, kSpiBus };
  ImuTruthSample truth_;
  double sample_rate_hz_ = kDefaultSampleRateHz;
  bool reported_overflow_ = false;
};

}  // namespace hemerion::sensors::imu::fmu

/// @cond FMI_ENTRY_POINTS
/// fmu4cpp's C entry points. Excluded from the API reference: they are
/// the FMI 2.0/3.0 ABI the packaging layer requires, not Hemerion API,
/// and fmu4cpp's own headers are not part of the Doxygen input.
fmu4cpp::model_info fmu4cpp::get_model_info()
{
  model_info info;
  info.modelName = "HemerionImuSimulator";
  info.author = "Onur Tuncer, Istanbul Technical University";
  info.description = "Body-frame truth-state-to-raw-register-counts IMU hardware simulator for SWIL/HIL co-simulation";
  // Names such as f_x_mps2 carry no FMI structured-naming hierarchy.
  info.variableNamingConvention = "flat";
  return info;
}

FMU4CPP_INSTANTIATE(hemerion::sensors::imu::fmu::ImuSimulatorFmu);
/// @endcond
