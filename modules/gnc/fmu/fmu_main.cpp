// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file fmu_main.cpp
/// @brief The navigation side of the flight computer, exported as an FMI Co-Simulation FMU (sensor fusion step 10).
///
/// Where the sensor FMUs are the *parts* -- truth in, bytes out on the bus the real part uses -- this FMU is the
/// *board that reads them*: it is the bus master. In exit_initialisation_mode() it attaches to the IMU's shared-memory
/// SPI bus and the BMP390's shared-memory I2C bus and brings both parts up with the unmodified on-target drivers
/// (ImuSpiDriver::probe, Bmp390Driver::probe), and it binds the UDP port the GPS FMU sends UBX-NAV-PVT to -- the host
/// stand-in for the receiver's UART. Every step it drains all three exactly as the flight computer does (GpsDriver
/// byte by byte, ImuSpiDriver::poll + convert_raw_to_si, Bmp390Driver::read_sample) and feeds the samples to
/// hemerion::gnc::NavigationFilter. The estimate leaves on FMI outputs.
///
/// **One process, in lockstep.** examples/f16_trim_ecos can run the same drivers and filter in a second process
/// (f16_flight_computer --nav-config), which polls on the wall clock. Here the master steps this FMU after the
/// sensor FMUs, in the same process: each step it reads exactly what the parts produced in that step, so a seeded run
/// gives the same estimate every time and no pacing is needed. The host must therefore (a) add this FMU *after* the
/// sensor FMUs, so their buses exist when this one initialises, and (b) step the FMUs sequentially in that order; the
/// f16_trim_cosim --gnc mode does both.
///
/// **The only truth it sees.** The `init_*` inputs carry the plant's state at the start time; they are read once, at
/// the first step (the first moment a master's connections are guaranteed to have delivered them), and ignored
/// afterwards. That hand-over stands in for the alignment step 11 brings, and
/// heading in particular comes from it, never from the GNSS course. The frame origin (`lat0_deg`, `lon0_deg`,
/// `alt0_m`) is a parameter, with the Earth rotation angle zero at the start time.
///
/// **Time bases** are the flight computer's: IMU samples at their payload stamp, GNSS fixes at their validity time
/// (start time + (epoch index - 1) x `fix_period_s`), BMP390 conversions at SENSORTIME unwrapped against the IMU. A
/// fix that arrives after the filter has passed its validity time -- `--gps-latency` -- is applied by rewind and
/// replay over a 2.55 s window.
///
/// **Decoded samples.** The newest sample each driver decoded leaves on outputs of its own, for a master that flies an
/// external autopilot on the same measurements the filter gets (ADR-0001). The names, units and rules are the PX4
/// measurement contract, version 1 (interfaces/px4_measurement_v1.json, owned by Aetherion); a value is published as
/// decoded, before the filter gates, rewinds or refuses it, and the estimate does not depend on these outputs.
///
/// **Magnetometer.** Off by default. With `use_magnetometer` = 1 the FMU also drives the MMC5983MA. That part's
/// bring-up measures twice and waits for each result, and its FMU answers only inside its own first step, so the
/// driver's probe() runs on a thread of its own from initialisation to this FMU's first step; the part's FMU holds that
/// step for it (its `bring_up_timeout_s` must be above 0), and everything takes effect at the start time. The part has
/// no clock of its own: a reading is stamped with the end of the step it is read in, less `mag_latency_s`. The
/// reference field is the World Magnetic Model's at the newest GNSS fix. `mag_sigma_ut` = 0 publishes the readings
/// without giving them to the filter.
///
/// Not here: alignment, the magnetic calibration itself (its result is a set of parameters, applied to each reading
/// before the filter), fault logic, and any file output -- an FMU's results are its outputs, which the host logs.

#include "hemerion/gnc/geodesy.h"
#include "hemerion/gnc/lci_frame.h"
#include "hemerion/gnc/navigation_filter.h"
#include "hemerion/gnc/sqrt_filter.h"

#include "Hemerion/baro/baro_types.h"
#include "Hemerion/baro/bmp390/bmp390_driver.h"
#include "Hemerion/baro/bmp390/bmp390_registers.h"
#include "Hemerion/gps/gpsDriver.hpp"
#include "Hemerion/imu/imu_conversion.h"
#include "Hemerion/imu/imu_spi_driver.h"
#include "Hemerion/imu/imu_types.h"
#include "Hemerion/mag/mag_types.h"
#include "Hemerion/mag/magnetic_calibration.h"
#include "Hemerion/mag/mmc5983ma/mmc5983ma_driver.h"
#include "Hemerion/mag/mmc5983ma/mmc5983ma_registers.h"
#include "Hemerion/mag/world_magnetic_model.h"

#include <hemerion/sim/i2c_shm/i2c_shm_link.h>
#include <hemerion/sim/spi_shm/spi_shm_link.h>
#include <hemerion/sim/udp_bridge/udp_receiver.h>

#include <fmu4cpp/fmu_base.hpp>
#include <fmu4cpp/fmu_except.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <thread>

namespace hemerion::gnc::fmu
{

namespace
{

using fmu4cpp::causality_t;
using fmu4cpp::initial_t;
using fmu4cpp::variability_t;
using sensors::baro::BaroSample;
using sensors::baro::bmp390::Bmp390Config;
using sensors::baro::bmp390::Bmp390Driver;
using sensors::baro::bmp390::Bmp390Error;
using sensors::baro::bmp390::Bmp390I2cBus;
using sensors::baro::bmp390::Bmp390ReadResult;
using sensors::baro::bmp390::kBmp390I2cAddressPrimary;
using sensors::gps::GpsDriver;
using sensors::gps::GpsFix;
using sensors::gps::GpsFixType;
using sensors::gps::GpsParseError;
using sensors::gps::GpsProtocol;
using sensors::imu::ImuRawSample;
using sensors::imu::ImuSample;
using sensors::imu::ImuSpiBus;
using sensors::imu::ImuSpiDriver;
using sensors::imu::ImuSpiError;
using sensors::mag::MagCorrection;
using sensors::mag::MagSample;
using sensors::mag::WmmError;
using sensors::mag::WmmField;
using sensors::mag::WorldMagneticModel;
using sensors::mag::mmc5983ma::kMmc5983maI2cAddress;
using sensors::mag::mmc5983ma::Mmc5983maConfig;
using sensors::mag::mmc5983ma::Mmc5983maDriver;
using sensors::mag::mmc5983ma::Mmc5983maError;
using sensors::mag::mmc5983ma::Mmc5983maI2cBus;
using sensors::mag::mmc5983ma::Mmc5983maReadResult;
using sim::i2c_shm::I2cShmController;
using sim::spi_shm::SpiShmController;
using sim::udp_bridge::UdpReceiver;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kSensortimeWrap_s = 512.0;
/// Where the magnetometer bias starts in the state and in the error vector: its variables are registered apart.
constexpr std::size_t kFirstMagState = kStateDim - 3;
constexpr std::size_t kFirstMagError = kErrorDim - 3;
/// A transfer a live peripheral does not answer within this is a hung part, not a busy one.
constexpr auto kTransferTimeout = std::chrono::milliseconds(1000);

/// The bus a part sits on: the same default name and the same environment variable its FMU reads, so retargeting a
/// bus in a launch script moves both ends together.
std::string bus_name(const char* env_variable, const char* default_name)
{
  // std::getenv is flagged deprecated by the Windows SDK only as an MSVC CRT nag; it is the portable way to do this.
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#elif defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
  const char* value = std::getenv(env_variable);  // NOLINT(concurrency-mt-unsafe): read once, at initialisation
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif
  return (value != nullptr && *value != '\0') ? std::string(value) : std::string(default_name);
}

/// ImuSpiBus over the shared-memory SPI bus: on the STM32 these are HAL_SPI_TransmitReceive between two GPIO writes,
/// and a read of the DRDY pin.
class ShmImuBus final : public ImuSpiBus
{
public:
  explicit ShmImuBus(SpiShmController& controller) : controller_(controller) {}

  bool transfer(const std::uint8_t* tx, std::uint8_t* rx, std::size_t length) override
  {
    return controller_.transfer(tx, rx, length, kTransferTimeout);
  }

  [[nodiscard]] bool data_ready_line() const override { return controller_.data_ready(); }

private:
  SpiShmController& controller_;
};

/// Bmp390I2cBus over the shared-memory I2C bus: on the STM32 these are HAL_I2C_Mem_Read/Write and a GPIO read.
class ShmBaroBus final : public Bmp390I2cBus
{
public:
  explicit ShmBaroBus(I2cShmController& controller) : controller_(controller) {}

  bool write_register(std::uint8_t reg, std::uint8_t value) override
  {
    const std::array<std::uint8_t, 2> frame = { reg, value };
    return controller_.transaction(
               kBmp390I2cAddressPrimary, frame.data(), frame.size(), nullptr, 0, kTransferTimeout) ==
           I2cShmController::Result::kOk;
  }

  bool read_registers(std::uint8_t reg, std::uint8_t* out, std::size_t count) override
  {
    return controller_.transaction(kBmp390I2cAddressPrimary, &reg, 1, out, count, kTransferTimeout) ==
           I2cShmController::Result::kOk;
  }

  void delay_ms(std::uint32_t milliseconds) override
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
  }

  [[nodiscard]] bool interrupt_line() const override { return controller_.interrupt_line(); }

private:
  I2cShmController& controller_;
};

/// Mmc5983maI2cBus over the shared-memory I2C bus.
class ShmMagBus final : public Mmc5983maI2cBus
{
public:
  explicit ShmMagBus(I2cShmController& controller) : controller_(controller) {}

  bool write_register(std::uint8_t reg, std::uint8_t value) override
  {
    const std::array<std::uint8_t, 2> frame = { reg, value };
    return controller_.transaction(kMmc5983maI2cAddress, frame.data(), frame.size(), nullptr, 0, kTransferTimeout) ==
           I2cShmController::Result::kOk;
  }

  bool read_registers(std::uint8_t reg, std::uint8_t* out, std::size_t count) override
  {
    return controller_.transaction(kMmc5983maI2cAddress, &reg, 1, out, count, kTransferTimeout) ==
           I2cShmController::Result::kOk;
  }

  void delay_ms(std::uint32_t milliseconds) override
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
  }

  /// Not used: the FMU stamps a reading itself, in simulation time.
  [[nodiscard]] std::uint64_t now_us() const override { return 0; }

  [[nodiscard]] bool interrupt_line() const override { return controller_.interrupt_line(); }

private:
  I2cShmController& controller_;
};

}  // namespace

/// @brief Co-simulation slave running the flight computer's sensor ingest and navigation filter.
class GncFmu final : public fmu4cpp::fmu_base
{
public:
  /// The filter: 640 IMU snapshots (2.55 s at 250 Hz) for late GNSS fixes, as the host flight computer keeps.
  using Filter = NavigationFilter<640, 512, 64>;

  FMU4CPP_CTOR(GncFmu)
  {
    register_parameters();
    register_initial_state();
    register_estimate();
    register_diagnostics();
    register_replay();
    register_magnetometer();
    // Last, so that the value references of everything above are the ones hosts already use.
    register_measurements();
  }

  ~GncFmu() override { release(); }
  GncFmu(const GncFmu&) = delete;
  GncFmu& operator=(const GncFmu&) = delete;
  GncFmu(GncFmu&&) = delete;
  GncFmu& operator=(GncFmu&&) = delete;

  /// Attaches to the three sensor links and brings the parts up -- before the first step, which the IMU's and the
  /// BMP390's FMUs hold until a controller has. Not in the constructor: the build-time modelDescription.xml generator
  /// instantiates the model to enumerate its variables, which must not touch a bus.
  void exit_initialisation_mode() override
  {
    start_time_s_ = currentTime();
    const auto wait = std::chrono::milliseconds(static_cast<long long>(bus_wait_s_ * 1000.0));

    spi_ = SpiShmController::attach_within(bus_name("HEMERION_IMU_FMU_SPI_BUS", "hemerion_imu_spi"), wait);
    if (!spi_)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] No IMU on its SPI bus -- add this FMU after the sensor FMUs");
    }
    i2c_ = I2cShmController::attach_within(bus_name("HEMERION_BMP390_FMU_I2C_BUS", "hemerion_bmp390_i2c"), wait);
    if (!i2c_)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] No BMP390 on its I2C bus -- add this FMU after the sensor FMUs");
    }
    gps_ = UdpReceiver::create(static_cast<std::uint16_t>(gps_port_));
    if (!gps_)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] Cannot bind UDP port " + std::to_string(gps_port_) +
                                 " for the GPS stream (is f16_flight_computer still running?)");
    }

    imu_bus_ = std::make_unique<ShmImuBus>(*spi_);
    imu_driver_ = std::make_unique<ImuSpiDriver>(*imu_bus_);
    if (imu_driver_->probe() != ImuSpiError::kNone)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] IMU bring-up failed (WHO_AM_I or a transfer)");
    }
    baro_bus_ = std::make_unique<ShmBaroBus>(*i2c_);
    baro_driver_ = std::make_unique<Bmp390Driver>(*baro_bus_);
    if (baro_driver_->probe(Bmp390Config{}) != Bmp390Error::kNone)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] BMP390 bring-up failed (CHIP_ID, NVM or a transaction)");
    }
    if (!sensors::imu::imu_range_from_name(std::to_string(imu_range_dps_), imu_range_))
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] imu_range_dps must be 250, 500 or 2000");
    }
    gps_driver_ = std::make_unique<GpsDriver>(GpsProtocol::kUbx);
    debugLog(fmiOK, "[hemerion_gnc_fmu] IMU and BMP390 up, GPS on UDP " + std::to_string(gps_port_));
    if (use_magnetometer_ != 0)
    {
      start_magnetometer(wait);
    }
  }

  /// Releases the links. The parts keep their buses; the sensor FMUs power them down.
  void terminate() override { release(); }

  /// fmi2Reset equivalent: back to the state after construction, links released.
  void reset() override
  {
    release();
    filter_.reset();
    counters_ = {};
    imu_out_ = {};
    baro_out_ = {};
    gnss_out_ = {};
    mag_out_ = {};
    mag_samples_ = 0;
    mag_nis_mean_ = 0.0;
    unhealthy_mag_ = 0;
    field_time_s_ = -1.0;
    // The epoch index is the GNSS validity time: a restarted run counts its epochs from one again.
    epochs_ = 0;
    nis_sum_ = {};
    nav_valid_ = 0;
    nav_valid_since_s_ = -1.0;
    nis_count_ = {};
    gnss_delay_max_s_ = 0.0;
  }

protected:
  bool do_step(double dt) override
  {
    if (!gps_driver_)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] Stepped before initialisation mode was exited");
    }
    if (!filter_)
    {
      // The initial state is latched here, not in exit_initialisation_mode(): a master transfers connections after
      // every model has left initialisation, and a plant may only compute its initial outputs on leaving it, so the
      // hand-over is first valid now. The filter's clock starts at the start time regardless.
      start_filter();
      finish_magnetometer_bring_up();
      debugLog(fmiOK,
               "[hemerion_gnc_fmu] Navigation filter started from the handed-over state at t = " +
                   std::to_string(start_time_s_) + " s");
    }
    // Measurements first, then the IMU: a fix or a conversion from this step is held until the IMU samples of this
    // step reach it, so only a measurement that really arrived late (receiver latency) costs a rewind.
    drain_gps();
    poll_baro();
    poll_magnetometer(currentTime() + dt);
    poll_imu();
    publish();
    return true;
  }

private:
  // ---- variables -------------------------------------------------------------------------------------------------

  void register_parameters()
  {
    const auto parameter = [this](const char* name, double* value, const char* description) {
      register_real(name, value)
          .setCausality(causality_t::PARAMETER)
          .setVariability(variability_t::FIXED)
          .setDescription(description);
    };
    parameter("lat0_deg", &lat0_deg_, "Frame origin: geodetic latitude [deg]; NED at the start time");
    parameter("lon0_deg", &lon0_deg_, "Frame origin: longitude [deg]");
    parameter("alt0_m", &alt0_m_, "Frame origin: height above the WGS-84 ellipsoid [m]");
    parameter("fix_period_s", &fix_period_s_, "GNSS epoch period: maps the epoch index to its validity time [s]");
    parameter("bus_wait_s", &bus_wait_s_, "Wall-clock time to wait for each sensor bus at initialisation [s]");
    parameter("baro_sigma_m", &baro_sigma_m_, "Pressure-altitude noise given to the filter [m]");
    parameter("gnss_horizontal_sigma_m", &gnss_horizontal_sigma_m_, "Used when a fix carries no hAcc [m]");
    parameter("gnss_vertical_sigma_m", &gnss_vertical_sigma_m_, "Used when a fix carries no vAcc [m]");
    parameter("gnss_speed_sigma_m_s", &gnss_speed_sigma_m_s_, "Used when a fix carries no sAcc [m/s]");
    parameter("gyro_noise_density", &noise_.gyro, "Gyro white noise density [rad/s/sqrt(Hz)]");
    parameter("accel_noise_density", &noise_.accel, "Accelerometer white noise density [m/s^2/sqrt(Hz)]");
    parameter("gyro_bias_walk", &noise_.gyroBiasWalk, "Gyro bias random walk [rad/s/sqrt(s)]");
    parameter("accel_bias_walk", &noise_.accelBiasWalk, "Accelerometer bias random walk [m/s^2/sqrt(s)]");
    parameter("baro_bias_walk", &noise_.baroBiasWalk, "Barometer bias random walk [m/sqrt(s)]");
    parameter("gate_nis_gnss",
              &gate_nis_gnss_,
              "Innovation gate on GNSS position and velocity: NIS above this is not applied (3 dof; 16.27 is the 0.1 % "
              "point). 0: no gate");
    parameter("gate_nis_baro",
              &gate_nis_baro_,
              "Innovation gate on the barometer: NIS above this is not applied (1 dof; 10.83 is the 0.1 % point). 0: "
              "no gate");
    register_integer("gate_unhealthy_after", &gate_unhealthy_after_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("A sensor is unhealthy after this many of its measurements in a row were gated");
    parameter("alignment_time_s",
              &alignment_time_s_,
              "GNSS-aided time after which the estimate is declared valid [s]; 0: at the first fix");
    parameter("init_sigma_attitude_rad", &sigma_.attitude_rad, "Initial attitude sigma, world frame [rad]");
    parameter("init_sigma_velocity_m_s", &sigma_.velocity_m_s, "Initial velocity sigma [m/s]");
    parameter("init_sigma_position_m", &sigma_.position_m, "Initial position sigma [m]");
    parameter("init_sigma_gyro_bias_rad_s", &sigma_.gyroBias_rad_s, "Initial gyro bias sigma [rad/s]");
    parameter("init_sigma_accel_bias_m_s2", &sigma_.accelBias_m_s2, "Initial accelerometer bias sigma [m/s^2]");
    parameter("init_sigma_baro_bias_m", &sigma_.baroBias_m, "Initial barometer bias sigma [m]");
    register_integer("gps_port", &gps_port_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("UDP port the GPS FMU sends UBX-NAV-PVT to");
    register_integer("imu_range_dps", &imu_range_dps_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("IMU gyro full scale [deg/s]: 250, 500 or 2000; must match the IMU FMU's (not on the wire)");
  }

  void register_initial_state()
  {
    const auto input = [this](const char* name, double* value, const char* description) {
      register_real(name, value).setCausality(causality_t::INPUT).setDescription(description);
    };
    input("init_lat_deg", &init_lat_deg_, "Initial state hand-over (read once, at the first step): latitude [deg]");
    input("init_lon_deg", &init_lon_deg_, "Initial state hand-over: longitude [deg]");
    input("init_alt_m", &init_.position.height_m, "Initial state hand-over: height above the ellipsoid [m]");
    input("init_v_north_m_s", init_.v_ned.data(), "Initial state hand-over: NED velocity, north [m/s]");
    input("init_v_east_m_s", &init_.v_ned[1], "Initial state hand-over: NED velocity, east [m/s]");
    input("init_v_down_m_s", &init_.v_ned[2], "Initial state hand-over: NED velocity, down [m/s]");
    input("init_yaw_rad", &init_.yaw_rad, "Initial state hand-over: yaw, ZYX body -> NED [rad]");
    input("init_pitch_rad", &init_.pitch_rad, "Initial state hand-over: pitch [rad]");
    input("init_roll_rad", &init_.roll_rad, "Initial state hand-over: roll [rad]");
  }

  void register_estimate()
  {
    const auto output = [this](const std::string& name, double* value, const std::string& description) {
      register_real(name, value)
          .setCausality(causality_t::OUTPUT)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    output("nav_time_s", &nav_time_s_, "Time of the estimate: the newest IMU sample [s]");
    output("lat_deg", &lat_deg_, "Estimated geodetic latitude [deg]");
    output("lon_deg", &lon_deg_, "Estimated longitude [deg]");
    output("alt_m", &alt_m_, "Estimated height above the ellipsoid [m]");
    output("v_north_m_s", v_ned_.data(), "Estimated NED velocity relative to the Earth, north [m/s]");
    output("v_east_m_s", &v_ned_[1], "Estimated NED velocity, east [m/s]");
    output("v_down_m_s", &v_ned_[2], "Estimated NED velocity, down [m/s]");
    output("yaw_rad", euler_.data(), "Estimated yaw, ZYX body -> NED [rad]");
    output("pitch_rad", &euler_[1], "Estimated pitch [rad]");
    output("roll_rad", &euler_[2], "Estimated roll [rad]");

    // The filter's own state and sigmas, named as the columns of nav_estimate.csv (examples/common/log_contract.hpp)
    // so a host can write that log -- and compare_navigation.py read it -- unchanged.
    constexpr std::array<const char*, kFirstMagState> kState = {
      "r00",        "r01",        "r02",       "r10",       "r11",       "r12",      "r20",   "r21",
      "r22",        "v_x_m_s",    "v_y_m_s",   "v_z_m_s",   "p_x_m",     "p_y_m",    "p_z_m", "bg_x_rad_s",
      "bg_y_rad_s", "bg_z_rad_s", "ba_x_m_s2", "ba_y_m_s2", "ba_z_m_s2", "b_baro_m",
    };
    constexpr std::array<const char*, kFirstMagError> kSigma = {
      "sig_att_x_rad", "sig_att_y_rad", "sig_att_z_rad", "sig_v_x_m_s",    "sig_v_y_m_s",    "sig_v_z_m_s",
      "sig_p_x_m",     "sig_p_y_m",     "sig_p_z_m",     "sig_bg_x_rad_s", "sig_bg_y_rad_s", "sig_bg_z_rad_s",
      "sig_ba_x_m_s2", "sig_ba_y_m_s2", "sig_ba_z_m_s2", "sig_b_baro_m",
    };
    for (std::size_t i = 0; i < kState.size(); ++i)
    {
      output(kState[i], &state_[i], "Filter state in the launch-centred inertial frame (nav_estimate.csv column)");
    }
    for (std::size_t i = 0; i < kSigma.size(); ++i)
    {
      output(kSigma[i], &sigma_out_[i], "Filter sigma in physical coordinates (nav_estimate.csv column)");
    }
  }

  void register_diagnostics()
  {
    const auto counter = [this](const char* name, int* value, const char* description) {
      register_integer(name, value)
          .setCausality(causality_t::OUTPUT)
          .setVariability(variability_t::DISCRETE)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    counter("imu_samples", &counters_.imu_samples, "IMU samples propagated");
    counter("gnss_fixes", &counters_.gnss_fixes, "3D fixes handed to the filter");
    counter("baro_samples", &counters_.baro_samples, "BMP390 conversions handed to the filter");
    counter("updates_applied", &counters_.applied, "Measurement updates applied");
    counter("updates_rejected", &counters_.rejected, "Updates the filter refused (non-finite, non-positive S)");
    counter("updates_gated", &counters_.gated, "Updates stopped by the innovation gate (not applied)");
    counter("unhealthy_gnss_position", &counters_.unhealthy[0], "1 while the GNSS position is gated, over and over");
    counter("unhealthy_gnss_velocity", &counters_.unhealthy[1], "1 while the GNSS velocity is gated, over and over");
    counter("unhealthy_baro", &counters_.unhealthy[2], "1 while the barometer is gated, over and over");
    counter("updates_too_old", &counters_.too_old, "Measurements older than the rewind window: refused");
    counter("rewinds", &counters_.rewinds, "Late measurements applied by rewind and replay");
    counter("nav_valid", &nav_valid_, "1 once GNSS has aligned the filter; before that, do not fly on the estimate");
    const auto mean = [this](const char* name, double* value, const char* description) {
      register_real(name, value)
          .setCausality(causality_t::OUTPUT)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    mean("nis_mean_gnss_position", nis_mean_.data(), "Mean NIS of the GNSS position updates so far (expected 3)");
    mean("nis_mean_gnss_velocity", &nis_mean_[1], "Mean NIS of the GNSS velocity updates so far (expected 3)");
    mean("nis_mean_baro", &nis_mean_[2], "Mean NIS of the barometer updates so far (expected 1)");
    mean("nav_valid_since_s", &nav_valid_since_s_, "Simulation time at which nav_valid became 1 [s]; -1 before");
    mean("gnss_delay_max_s", &gnss_delay_max_s_, "Largest validity-to-application delay of a GNSS update [s]");
  }

  void register_replay()
  {
    register_integer("replay_intervals_per_step", &replay_intervals_per_step_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("Late measurements: IMU intervals re-run per IMU sample, as on the target. 0: all at once; 1 "
                        "is "
                        "refused");
    register_integer("replaying", &replaying_)
        .setCausality(causality_t::OUTPUT)
        .setVariability(variability_t::DISCRETE)
        .setInitial(initial_t::CALCULATED)
        .setDescription("1 while a spread replay has not caught up: the estimate lacks the late measurements");
  }

  /// The channels of the PX4 measurement contract this FMU decodes. A channel has all its ports or none:
  /// scripts/check_px4_measurement_ports.py holds the packaged model description against the contract.
  void register_measurements()
  {
    const auto integer = [this](const char* name, int* value, const char* description) {
      register_integer(name, value)
          .setCausality(causality_t::OUTPUT)
          .setVariability(variability_t::DISCRETE)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    const auto real = [this](const char* name, double* value, const char* description) {
      register_real(name, value)
          .setCausality(causality_t::OUTPUT)
          .setVariability(variability_t::DISCRETE)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    integer("meas_contract_version", &meas_contract_version_, "PX4 measurement contract implemented (ADR-0001)");

    integer("imu_count", &imu_out_.count, "IMU samples decoded so far");
    real("imu_t_s", &imu_out_.t_s, "Validity time of the newest IMU sample, its payload stamp [s]");
    real("imu_f_x_m_s2", imu_out_.f_m_s2.data(), "Decoded specific force, body x (forward) [m/s^2]");
    real("imu_f_y_m_s2", &imu_out_.f_m_s2[1], "Decoded specific force, body y (right) [m/s^2]");
    real("imu_f_z_m_s2", &imu_out_.f_m_s2[2], "Decoded specific force, body z (down) [m/s^2]");
    real("imu_p_rad_s", imu_out_.w_rad_s.data(), "Decoded body rate relative to inertial space, x [rad/s]");
    real("imu_q_rad_s", &imu_out_.w_rad_s[1], "Decoded body rate relative to inertial space, y [rad/s]");
    real("imu_r_rad_s", &imu_out_.w_rad_s[2], "Decoded body rate relative to inertial space, z [rad/s]");

    integer("baro_count", &baro_out_.count, "BMP390 conversions decoded so far");
    real("baro_t_s", &baro_out_.t_s, "Validity time of the newest conversion, SENSORTIME unwrapped [s]");
    real("baro_p_pa", &baro_out_.p_pa, "Decoded static pressure [Pa]");
    real("baro_temp_c", &baro_out_.temp_c, "Decoded die temperature [degC]");

    integer("gnss_count", &gnss_out_.count, "NAV-PVT epochs decoded so far, with or without a fix");
    real("gnss_t_s", &gnss_out_.t_s, "Validity time of the newest epoch [s]");
    integer(
        "gnss_fix_type", &gnss_out_.fix_type, "Fix type as MAVLink numbers it: 1 none, 2 two-, 3 three-dimensional");
    real("gnss_lat_deg", &gnss_out_.lat_deg, "Decoded geodetic latitude [deg]");
    real("gnss_lon_deg", &gnss_out_.lon_deg, "Decoded longitude [deg]");
    real("gnss_alt_m", &gnss_out_.alt_m, "Decoded height above the WGS-84 ellipsoid [m]");
    real("gnss_v_north_m_s", gnss_out_.v_ned_m_s.data(), "Decoded velocity relative to the Earth, north [m/s]");
    real("gnss_v_east_m_s", &gnss_out_.v_ned_m_s[1], "Decoded velocity relative to the Earth, east [m/s]");
    real("gnss_v_down_m_s", &gnss_out_.v_ned_m_s[2], "Decoded velocity relative to the Earth, down [m/s]");
    real("gnss_h_acc_m", &gnss_out_.h_acc_m, "Receiver-reported horizontal accuracy, 1 sigma [m]");
    real("gnss_v_acc_m", &gnss_out_.v_acc_m, "Receiver-reported vertical accuracy, 1 sigma [m]");
    real("gnss_s_acc_m_s", &gnss_out_.s_acc_m_s, "Receiver-reported speed accuracy, 1 sigma [m/s]");

    // Present in every build, at count 0 while the part is not driven.
    integer("mag_count", &mag_out_.count, "Magnetometer readings decoded so far");
    real("mag_t_s", &mag_out_.t_s, "Validity time of the newest reading [s]");
    real("mag_x_ut", mag_out_.b_ut.data(), "Decoded magnetic field, body x (forward) [uT]");
    real("mag_y_ut", &mag_out_.b_ut[1], "Decoded magnetic field, body y (right) [uT]");
    real("mag_z_ut", &mag_out_.b_ut[2], "Decoded magnetic field, body z (down) [uT]");
  }

  void register_magnetometer()
  {
    register_integer("use_magnetometer", &use_magnetometer_)
        .setCausality(causality_t::PARAMETER)
        .setVariability(variability_t::FIXED)
        .setDescription("1: drive the MMC5983MA and fuse it; its FMU must be stepped before this one, with its "
                        "bring_up_timeout_s above 0. 0: leave the part alone");
    const auto parameter = [this](const char* name, double* value, const char* description) {
      register_real(name, value)
          .setCausality(causality_t::PARAMETER)
          .setVariability(variability_t::FIXED)
          .setDescription(description);
    };
    parameter("mag_date_year", &mag_date_year_, "Date of the reference field, World Magnetic Model [decimal year]");
    parameter("mag_sigma_ut",
              &mag_sigma_ut_,
              "Field noise per axis given to the filter [uT]. 0: readings are published, not fused");
    parameter(
        "mag_latency_s", &mag_latency_s_, "Age of the field in a reading at the end of the step it is read in [s]");
    parameter("mag_bias_walk", &noise_.magBiasWalk, "Magnetometer bias random walk [uT/sqrt(s)]");
    parameter("init_sigma_mag_bias_ut", &sigma_.magBias_ut, "Initial magnetometer bias sigma [uT]");
    constexpr std::array<const char*, 3> kHardIron = { "mag_cal_hard_iron_x_ut",
                                                       "mag_cal_hard_iron_y_ut",
                                                       "mag_cal_hard_iron_z_ut" };
    constexpr std::array<const char*, 3> kAxes = { "x", "y", "z" };
    for (std::size_t i = 0; i < 3; ++i)
    {
      parameter(kHardIron[i], &mag_correction_.hard_iron_ut[i], "Calibrated hard iron, subtracted first [uT]");
      for (std::size_t j = 0; j < 3; ++j)
      {
        parameter((std::string("mag_cal_matrix_") + kAxes[i] + kAxes[j]).c_str(),
                  &mag_correction_.soft_iron_inverse[i][j],
                  "Calibrated soft-iron correction, body axes; the identity corrects nothing. The mag_* outputs stay "
                  "uncorrected");
      }
    }
    parameter("gate_nis_mag",
              &gate_nis_mag_,
              "Innovation gate on the magnetometer: NIS above this is not applied (3 dof). 0: no gate");

    const auto integer = [this](const char* name, int* value, const char* description) {
      register_integer(name, value)
          .setCausality(causality_t::OUTPUT)
          .setVariability(variability_t::DISCRETE)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    const auto real = [this](const char* name, double* value, const char* description) {
      register_real(name, value)
          .setCausality(causality_t::OUTPUT)
          .setVariability(variability_t::DISCRETE)
          .setInitial(initial_t::CALCULATED)
          .setDescription(description);
    };
    constexpr std::array<const char*, 3> kBias = { "b_mag_x_ut", "b_mag_y_ut", "b_mag_z_ut" };
    constexpr std::array<const char*, 3> kSigma = { "sig_b_mag_x_ut", "sig_b_mag_y_ut", "sig_b_mag_z_ut" };
    for (std::size_t i = 0; i < 3; ++i)
    {
      real(kBias[i], &state_[kFirstMagState + i], "Estimated magnetometer bias, body axes (nav_estimate.csv column)");
      real(kSigma[i], &sigma_out_[kFirstMagError + i], "Its sigma (nav_estimate.csv column)");
    }
    integer("mag_samples", &mag_samples_, "Magnetometer readings handed to the filter");
    real("nis_mean_mag", &mag_nis_mean_, "Mean NIS of the magnetometer updates so far (expected 3)");
    integer("unhealthy_mag", &unhealthy_mag_, "1 while the magnetometer is gated, over and over");
  }

  // ---- the loop --------------------------------------------------------------------------------------------------

  void start_filter()
  {
    const LciFrame frame = LciFrame::fromGeodetic({ lat0_deg_ * kDeg, lon0_deg_ * kDeg, alt0_m_ }, 0.0);
    init_.position.lat_rad = init_lat_deg_ * kDeg;
    init_.position.lon_rad = init_lon_deg_ * kDeg;
    // Era zero at the start time: the filter's clock is simulation time minus the start time.
    const SquareRootFilter::State x0 = stateFromGeodetic(frame, init_, 0.0);
    const etl::array<double, kNoiseDim> qc = processNoiseDiagonal(noise_);
    filter_ = std::make_unique<Filter>();
    GateConfig gate;
    if (gate_nis_gnss_ > 0.0)
    {
      gate.nisLimit[static_cast<std::size_t>(MeasurementKind::kGnssPosition)] = static_cast<float>(gate_nis_gnss_);
      gate.nisLimit[static_cast<std::size_t>(MeasurementKind::kGnssVelocity)] = static_cast<float>(gate_nis_gnss_);
    }
    if (gate_nis_baro_ > 0.0)
    {
      gate.nisLimit[static_cast<std::size_t>(MeasurementKind::kBarometer)] = static_cast<float>(gate_nis_baro_);
    }
    if (gate_nis_mag_ > 0.0)
    {
      gate.nisLimit[static_cast<std::size_t>(MeasurementKind::kMagnetometer)] = static_cast<float>(gate_nis_mag_);
    }
    gate.unhealthyAfter = static_cast<std::uint32_t>(gate_unhealthy_after_ > 0 ? gate_unhealthy_after_ : 0);
    filter_->setGate(gate);
    if (replay_intervals_per_step_ < 0 ||
        !filter_->setReplayBudget(static_cast<std::uint32_t>(replay_intervals_per_step_)))
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] replay_intervals_per_step must be 0, or 2 and more");
    }
    if (!filter_->setAlignmentTime(alignment_time_s_))
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] alignment_time_s must not be negative");
    }
    if (!filter_->initialise(frame, qc, 0.0, x0, initialCovarianceUpper(x0, sigma_)))
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] The initial covariance did not factorise");
    }
    publish();
  }

  /// Simulation time -> the filter's clock (zero at the start time).
  [[nodiscard]] double filter_time(double simulation_time_s) const { return simulation_time_s - start_time_s_; }

  void drain_gps()
  {
    if (!gps_)
    {
      return;
    }
    for (int datagrams = 0; datagrams < 64; ++datagrams)
    {
      const auto received = gps_->receive(datagram_.data(), datagram_.size(), std::chrono::milliseconds(0));
      if (!received)
      {
        return;
      }
      for (std::size_t i = 0; i < *received; ++i)
      {
        if (gps_driver_->feed(datagram_[i], 0, fix_) != GpsParseError::kNone)
        {
          continue;
        }
        ++epochs_;
        record_gnss();
        if (fix_.fix_type != GpsFixType::kFix3D)
        {
          continue;
        }
        GnssReading reading;
        reading.position = { fix_.latitude_deg * kDeg, fix_.longitude_deg * kDeg, fix_.altitude_m };
        reading.horizontalSigma_m =
            fix_.horizontal_accuracy_m > 0.0F ? fix_.horizontal_accuracy_m : gnss_horizontal_sigma_m_;
        reading.verticalSigma_m = fix_.vertical_accuracy_m > 0.0F ? fix_.vertical_accuracy_m : gnss_vertical_sigma_m_;
        reading.hasVelocity = fix_.ned_velocity_valid;
        reading.v_ned = { fix_.vel_north_mps, fix_.vel_east_mps, fix_.vel_down_mps };
        reading.speedSigma_m_s = fix_.speed_accuracy_mps > 0.0F ? fix_.speed_accuracy_mps : gnss_speed_sigma_m_s_;
        // The epoch index is the validity time, as in the flight computer: epoch 1 is the start-time position.
        refresh_reference_field(static_cast<double>(epochs_ - 1) * fix_period_s_, reading.position);
        (void)filter_->addGnss(static_cast<double>(epochs_ - 1) * fix_period_s_, reading);
        ++counters_.gnss_fixes;
        drain_updates();
      }
    }
  }

  /// The epoch the driver just completed, as decoded. An epoch without a 3D fix is published too, with its fix type:
  /// losing the fix is something the receiver reports.
  void record_gnss()
  {
    ++gnss_out_.count;
    gnss_out_.t_s = start_time_s_ + (static_cast<double>(epochs_ - 1) * fix_period_s_);
    switch (fix_.fix_type)
    {
      case GpsFixType::kFix3D:
        gnss_out_.fix_type = 3;
        break;
      case GpsFixType::kFix2D:
        gnss_out_.fix_type = 2;
        break;
      case GpsFixType::kNoFix:
        gnss_out_.fix_type = 1;
        break;
    }
    gnss_out_.lat_deg = fix_.latitude_deg;
    gnss_out_.lon_deg = fix_.longitude_deg;
    gnss_out_.alt_m = fix_.altitude_m;
    gnss_out_.v_ned_m_s = { fix_.vel_north_mps, fix_.vel_east_mps, fix_.vel_down_mps };
    gnss_out_.h_acc_m = fix_.horizontal_accuracy_m;
    gnss_out_.v_acc_m = fix_.vertical_accuracy_m;
    gnss_out_.s_acc_m_s = fix_.speed_accuracy_mps;
  }

  void poll_imu()
  {
    const sensors::imu::ImuScale scale = sensors::imu::imu_scale_for(imu_range_);
    while (imu_driver_->data_ready())
    {
      const ImuSpiDriver::PollResult result = imu_driver_->poll(imu_batch_.data(), imu_batch_.size());
      if (result.error != ImuSpiError::kNone || result.samples == 0)
      {
        return;
      }
      for (std::size_t i = 0; i < result.samples; ++i)
      {
        ImuSample sample;
        if (sensors::imu::convert_raw_to_si(imu_batch_[i], scale, sample) != sensors::imu::ImuConversionError::kNone)
        {
          continue;
        }
        ImuReading reading;
        reading.t_s = filter_time(static_cast<double>(sample.timestamp_us) * 1e-6);
        reading.gyro_rad_s = { sample.gyro_x, sample.gyro_y, sample.gyro_z };
        reading.accel_m_s2 = { sample.accel_x, sample.accel_y, sample.accel_z };
        ++imu_out_.count;
        imu_out_.t_s = static_cast<double>(sample.timestamp_us) * 1e-6;
        imu_out_.f_m_s2 = { sample.accel_x, sample.accel_y, sample.accel_z };
        imu_out_.w_rad_s = { sample.gyro_x, sample.gyro_y, sample.gyro_z };
        filter_->addImu(reading);
        drain_updates();
      }
    }
  }

  void poll_baro()
  {
    while (baro_driver_->data_ready())
    {
      BaroSample sample;
      if (baro_driver_->read_sample(sample) != Bmp390ReadResult::kSample)
      {
        return;
      }
      // SENSORTIME counts on the die and wraps every 512 s: place it in the wrap nearest the IMU's time.
      const double sensortime_s = filter_time(static_cast<double>(sample.timestamp_us) * 1e-6);
      const double reference = filter_->time();
      const double t = sensortime_s + (kSensortimeWrap_s * std::round((reference - sensortime_s) / kSensortimeWrap_s));
      ++baro_out_.count;
      baro_out_.t_s = start_time_s_ + t;
      baro_out_.p_pa = sample.pressure_pa;
      baro_out_.temp_c = sample.temperature_c;
      (void)filter_->addBarometer(t, static_cast<double>(sample.pressure_pa), static_cast<float>(baro_sigma_m_));
      ++counters_.baro_samples;
      drain_updates();
    }
  }

  /// Attaches to the magnetometer's bus and starts its bring-up on a thread; see the file comment for why.
  void start_magnetometer(std::chrono::milliseconds wait)
  {
    if (!WorldMagneticModel::covers(mag_date_year_))
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] mag_date_year is outside the World Magnetic Model's validity");
    }
    mag_i2c_ =
        I2cShmController::attach_within(bus_name("HEMERION_MMC5983MA_FMU_I2C_BUS", "hemerion_mmc5983ma_i2c"), wait);
    if (!mag_i2c_)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] No MMC5983MA on its I2C bus -- add this FMU after the sensor "
                                 "FMUs");
    }
    mag_bus_ = std::make_unique<ShmMagBus>(*mag_i2c_);
    mag_driver_ = std::make_unique<Mmc5983maDriver>(*mag_bus_);
    mag_bring_up_error_ = Mmc5983maError::kMeasurementTimeout;
    mag_cancel_ = false;
    mag_bring_up_ = std::thread([this, deadline = std::chrono::steady_clock::now() + wait] {
      // A measurement times out while the master has not reached the part's first step: start over, as a flight
      // computer does. Every attempt resets the part, and its FMU restarts its noise stream at each reset.
      while (mag_bring_up_error_ != Mmc5983maError::kNone && !mag_cancel_ &&
             std::chrono::steady_clock::now() < deadline)
      {
        mag_bring_up_error_ = mag_driver_->probe(Mmc5983maConfig{});
      }
    });
  }

  /// The part's FMU has stepped, so its bring-up is over one way or the other.
  void finish_magnetometer_bring_up()
  {
    if (!mag_bring_up_.joinable())
    {
      return;
    }
    mag_bring_up_.join();
    if (mag_bring_up_error_ != Mmc5983maError::kNone)
    {
      throw fmu4cpp::fatal_error("[hemerion_gnc_fmu] MMC5983MA bring-up failed: is its FMU stepped before this one, "
                                 "with bring_up_timeout_s above 0?");
    }
    refresh_reference_field(0.0, init_.position);
  }

  /// The World Magnetic Model at `position`, at most once a second: the field changes by some 0.03 uT per kilometre.
  void refresh_reference_field(double t_s, const GeodeticPosition& position)
  {
    if (!mag_driver_ || (field_time_s_ >= 0.0 && t_s < field_time_s_ + 1.0))
    {
      return;
    }
    WmmField field;
    if (WorldMagneticModel::field_ned(
            position.lat_rad / kDeg, position.lon_rad / kDeg, position.height_m, mag_date_year_, field) ==
        WmmError::kNone)
    {
      reference_ned_ut_ = { field.north_nt * 1e-3, field.east_nt * 1e-3, field.down_nt * 1e-3 };
      field_time_s_ = t_s;
    }
  }

  void poll_magnetometer(double step_end_s)
  {
    if (!mag_driver_)
    {
      return;
    }
    // The part keeps only its newest measurement, and measures at most once per step.
    MagSample sample;
    if (mag_driver_->read_sample(sample) != Mmc5983maReadResult::kSample)
    {
      return;
    }
    ++mag_out_.count;
    mag_out_.t_s = step_end_s - mag_latency_s_;
    mag_out_.b_ut = { sample.mag_x_ut, sample.mag_y_ut, sample.mag_z_ut };
    if (!(mag_sigma_ut_ > 0.0) || field_time_s_ < 0.0)
    {
      return;
    }
    MagReading reading;
    const std::array<double, 3> corrected = mag_correction_.apply(mag_out_.b_ut[0], mag_out_.b_ut[1], mag_out_.b_ut[2]);
    reading.field_ut = { static_cast<float>(corrected[0]),
                         static_cast<float>(corrected[1]),
                         static_cast<float>(corrected[2]) };
    reading.reference_ned_ut = reference_ned_ut_;
    reading.sigma_ut = static_cast<float>(mag_sigma_ut_);
    (void)filter_->addMagnetometer(filter_time(mag_out_.t_s), reading);
    ++mag_samples_;
    drain_updates();
  }

  void drain_updates()
  {
    for (const AppliedUpdate& u : filter_->appliedUpdates())
    {
      if (!u.result.applied)
      {
        continue;
      }
      const auto kind = static_cast<std::size_t>(u.kind);
      nis_sum_[kind] += static_cast<double>(u.result.nis);
      ++nis_count_[kind];
      if (u.kind == MeasurementKind::kGnssPosition || u.kind == MeasurementKind::kGnssVelocity)
      {
        gnss_delay_max_s_ = std::fmax(gnss_delay_max_s_, u.appliedAtImu_s - u.t_s);
      }
    }
    filter_->clearAppliedUpdates();
  }

  void publish()
  {
    const SquareRootFilter& f = filter_->filter();
    nav_time_s_ = start_time_s_ + filter_->time();
    for (std::size_t i = 0; i < kStateDim; ++i)
    {
      state_[i] = static_cast<double>(f.state()[i]);
    }
    std::array<double, kCovarianceUpperDim> upper{};
    f.covarianceUpper(upper.data());
    const auto variance = physicalVariance(f.state(), upper.data());
    for (std::size_t i = 0; i < kErrorDim; ++i)
    {
      sigma_out_[i] = std::sqrt(std::fmax(variance[i], 0.0));
    }
    const GeodeticState g = geodeticFromState(filter_->frame(), f.state(), filter_->time());
    lat_deg_ = g.position.lat_rad / kDeg;
    lon_deg_ = g.position.lon_rad / kDeg;
    alt_m_ = g.position.height_m;
    v_ned_ = { g.v_ned[0], g.v_ned[1], g.v_ned[2] };
    euler_ = { g.yaw_rad, g.pitch_rad, g.roll_rad };

    const NavigationCounters& c = filter_->counters();
    counters_.imu_samples = static_cast<int>(c.imuSamples);
    counters_.applied = static_cast<int>(c.measurementsApplied);
    counters_.rejected = static_cast<int>(c.measurementsRejected);
    counters_.gated = static_cast<int>(c.measurementsGated);
    for (std::size_t k = 0; k < counters_.unhealthy.size(); ++k)
    {
      counters_.unhealthy[k] = filter_->sensorHealth(static_cast<MeasurementKind>(k)).unhealthy ? 1 : 0;
    }
    unhealthy_mag_ = filter_->sensorHealth(MeasurementKind::kMagnetometer).unhealthy ? 1 : 0;
    constexpr auto kMag = static_cast<std::size_t>(MeasurementKind::kMagnetometer);
    mag_nis_mean_ = nis_count_[kMag] > 0 ? nis_sum_[kMag] / static_cast<double>(nis_count_[kMag]) : 0.0;
    counters_.too_old = static_cast<int>(c.measurementsTooOld);
    counters_.rewinds = static_cast<int>(c.rewinds);
    replaying_ = filter_->replaying() ? 1 : 0;
    if (nav_valid_ == 0 && filter_->validity() == NavigationValidity::kValid)
    {
      nav_valid_ = 1;
      nav_valid_since_s_ = start_time_s_ + filter_->time();
    }
    for (std::size_t k = 0; k < nis_mean_.size(); ++k)
    {
      nis_mean_[k] = nis_count_[k] > 0 ? nis_sum_[k] / static_cast<double>(nis_count_[k]) : 0.0;
    }
  }

  void release()
  {
    if (mag_bring_up_.joinable())
    {
      mag_cancel_ = true;
      mag_bring_up_.join();
    }
    mag_driver_.reset();
    mag_bus_.reset();
    mag_i2c_.reset();
    baro_driver_.reset();
    baro_bus_.reset();
    imu_driver_.reset();
    imu_bus_.reset();
    gps_driver_.reset();
    gps_.reset();
    i2c_.reset();
    spi_.reset();
  }

  // ---- parameters (Aetherion's replay defaults) ----
  double lat0_deg_ = 0.0;
  double lon0_deg_ = 0.0;
  double alt0_m_ = 0.0;
  double fix_period_s_ = 0.1;
  double bus_wait_s_ = 10.0;
  double baro_sigma_m_ = 1.0;
  double gnss_horizontal_sigma_m_ = 1.5;
  double gnss_vertical_sigma_m_ = 3.0;
  double gnss_speed_sigma_m_s_ = 0.1;
  double gate_nis_gnss_ = 0.0;  ///< 0: no gate
  double gate_nis_baro_ = 0.0;
  int gate_unhealthy_after_ = 10;
  int replay_intervals_per_step_ = 0;  ///< 0: at once
  NoiseDensity noise_;
  int use_magnetometer_ = 0;
  double mag_date_year_ = WorldMagneticModel::kValidFromYear;
  double mag_sigma_ut_ = static_cast<double>(MagReading{}.sigma_ut);
  double mag_latency_s_ = 0.004;
  double gate_nis_mag_ = 0.0;
  double alignment_time_s_ = kDefaultAlignmentTime_s;
  int nav_valid_ = 0;
  double nav_valid_since_s_ = -1.0;
  MagCorrection mag_correction_;  ///< identity until the master sets it
  InitialSigma sigma_;
  int gps_port_ = 5762;
  int imu_range_dps_ = 2000;

  // ---- inputs: the initial state ----
  double init_lat_deg_ = 0.0;
  double init_lon_deg_ = 0.0;
  GeodeticState init_;

  // ---- outputs ----
  double nav_time_s_ = 0.0;
  double lat_deg_ = 0.0;
  double lon_deg_ = 0.0;
  double alt_m_ = 0.0;
  std::array<double, 3> v_ned_{};
  std::array<double, 3> euler_{};
  std::array<double, kStateDim> state_{};
  std::array<double, kErrorDim> sigma_out_{};
  std::array<double, 3> nis_mean_{};
  double gnss_delay_max_s_ = 0.0;
  int replaying_ = 0;
  /// FMI integer outputs.
  struct Counters
  {
    int imu_samples = 0;
    int gnss_fixes = 0;
    int baro_samples = 0;
    int applied = 0;
    int rejected = 0;
    int too_old = 0;
    int rewinds = 0;
    int gated = 0;
    std::array<int, 3> unhealthy{};
  } counters_;

  // ---- outputs: the newest decoded samples (PX4 measurement contract) ----
  int meas_contract_version_ = 1;
  struct ImuOut
  {
    int count = 0;
    double t_s = 0.0;
    std::array<double, 3> f_m_s2{};
    std::array<double, 3> w_rad_s{};
  } imu_out_;
  struct BaroOut
  {
    int count = 0;
    double t_s = 0.0;
    double p_pa = 0.0;
    double temp_c = 0.0;
  } baro_out_;
  struct GnssOut
  {
    int count = 0;
    double t_s = 0.0;
    int fix_type = 1;  ///< No fix until the receiver says otherwise.
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;
    std::array<double, 3> v_ned_m_s{};
    double h_acc_m = 0.0;
    double v_acc_m = 0.0;
    double s_acc_m_s = 0.0;
  } gnss_out_;

  struct MagOut
  {
    int count = 0;
    double t_s = 0.0;
    std::array<double, 3> b_ut{};
  } mag_out_;
  int mag_samples_ = 0;
  double mag_nis_mean_ = 0.0;
  int unhealthy_mag_ = 0;

  // ---- the board ----
  double start_time_s_ = 0.0;
  sensors::imu::ImuRange imu_range_ = sensors::imu::ImuRange::k2000DpsPm40G;
  std::optional<SpiShmController> spi_;
  std::optional<I2cShmController> i2c_;
  std::optional<UdpReceiver> gps_;
  std::unique_ptr<ShmImuBus> imu_bus_;
  std::unique_ptr<ImuSpiDriver> imu_driver_;
  std::unique_ptr<ShmBaroBus> baro_bus_;
  std::unique_ptr<Bmp390Driver> baro_driver_;
  std::unique_ptr<GpsDriver> gps_driver_;
  std::optional<I2cShmController> mag_i2c_;
  std::unique_ptr<ShmMagBus> mag_bus_;
  std::unique_ptr<Mmc5983maDriver> mag_driver_;
  std::thread mag_bring_up_;  ///< runs from exit_initialisation_mode() to the first step
  std::atomic<bool> mag_cancel_{ false };
  Mmc5983maError mag_bring_up_error_ = Mmc5983maError::kNone;  ///< the thread's until it is joined
  Vec3 reference_ned_ut_{};
  double field_time_s_ = -1.0;  ///< when reference_ned_ut_ was evaluated; negative: not yet
  std::array<std::uint8_t, 2048> datagram_{};
  std::array<ImuRawSample, 64> imu_batch_{};
  GpsFix fix_;
  long epochs_ = 0;

  // ---- the filter ----
  std::unique_ptr<Filter> filter_;
  std::array<double, kSensorCount> nis_sum_{};  ///< indexed by SensorId
  std::array<long, kSensorCount> nis_count_{};
};

}  // namespace hemerion::gnc::fmu

/// @cond FMI_ENTRY_POINTS
/// fmu4cpp's C entry points: the FMI 2.0/3.0 ABI the packaging layer requires, not Hemerion API.
fmu4cpp::model_info fmu4cpp::get_model_info()
{
  model_info info;
  info.modelName = "HemerionGnc";
  info.author = "Onur Tuncer, Istanbul Technical University";
  info.description = "Flight computer navigation: on-target IMU/BMP390/GPS drivers as bus master, square-root "
                     "invariant EKF, estimate on FMI outputs";
  info.variableNamingConvention = "flat";
  return info;
}

FMU4CPP_INSTANTIATE(hemerion::gnc::fmu::GncFmu);
/// @endcond
