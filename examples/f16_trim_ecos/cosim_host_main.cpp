// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file cosim_host_main.cpp
/// @brief Ecos co-simulation host coupling Aetherion's F16Plant.fmu to all
/// four of Hemerion's hardware-simulator FMUs.
///
/// The scenarios are NASA TM-2015-218675's two open-loop **trim flyouts**,
/// selected with --case. Check-case 11 (the default): an F-16 trimmed for
/// subsonic straight-and-level flight over Kitty Hawk, NC at 10 013 ft and
/// 565.685 ft/s true airspeed (335 KTAS) on a 45 deg heading. Check-case 12:
/// the same aircraft from the same point on the same heading, trimmed at
/// 30 013 ft and Mach 2.01. Both fly open-loop for 200 s. `F16Plant.fmu` runs
/// its own trim solver during initialisation and seeds the control deflections
/// from the result, so nothing here closes a loop -- the aircraft simply flies
/// out of trim conditions, and the slow drift that follows (case 11: yaw
/// 45 -> 44.16 deg, +50 ft over the window in the published data; case 12: a
/// larger phugoid, +140 m in the drifting participant's solution) is the
/// check-case's content.
///
/// Topology (see examples/f16_trim_ecos/README.md):
///
///   F16Plant.fmu ──(FMI variables, Ecos connections)──> hemerion_gps_fmu.fmu
///    truth: lat/lon/alt, NED velocity   │                 noise + dynamics envelope
///           body rates, specific force  │                 + UBX-NAV-PVT
///           altitude, attitude          │                       │ UDP 127.0.0.1:5762
///                                       ├───────────> hemerion_imu_fmu.fmu
///                                       │                 noise + raw-count frames
///                                       │                       │ SPI over shared memory
///                                       ├───────────> hemerion_bmp390_fmu.fmu
///                                       │                 ISA + inverse compensation
///                                       │                       │ I2C over shared memory
///                                       └───────────> hemerion_mmc5983ma_fmu.fmu
///                                                         SET/RESET + hard iron
///                                                               │ I2C over shared memory
///                                                               v
///                                                      f16_flight_computer
///
/// **Why these two check-cases.** Case 11 is the only scenario in the set
/// where all three environment-dependent sensor stacks are valid at the same
/// time. The receiver holds a fix for the whole run (172 m/s and 3.05 km
/// clear every limit it has); 10 013 ft is squarely inside the barometer's
/// useful band; and 36 deg N gives the magnetometer a healthy horizontal field
/// component to find a heading in. Scenario 17 -- the two-stage rocket in
/// examples/rocket_gps_ecos -- can do none of that: it loses the fix at 31 s
/// and leaves the atmosphere. That makes the case-11 run the cross-sensor
/// consistency reference: baro altitude against GPS altitude, magnetic heading
/// against GPS course, all on one trajectory.
///
/// Case 12 is the same wiring with two different numbers -- an altitude and
/// an airspeed -- and nearly the opposite sensor story: at 610 m/s the
/// receiver is past dynModel 8's 500 m/s platform limit from the very first
/// epoch and never reports a fix; and the barometer spends
/// most of the flight below the BMP390's 300 hPa rated pressure floor with
/// its die below the -40 C rating. Only the magnetometer stays in band. The
/// point is that all of this arrives through exactly the code paths case 11
/// exercises when everything works -- no wiring changes, just a flight the
/// parts were not specified for.
///
/// The plant reports geodetic latitude/longitude in degrees and NED velocity
/// in m/s, which is what the GPS FMU takes, so every truth->receiver
/// connection is 1:1. Body-frame specific force comes straight off
/// `out.specificForce_*` -- (F_aero + F_thrust)/m at the CG, gravitation
/// excluded -- and connects 1:1 as well, as do body rates p/q/r. Both
/// requirements are version floors on Aetherion; CMakeLists.txt tests for the
/// ports rather than for a version string.
///
/// None of the sensor FMUs has FMI outputs -- their effect is the sensor bus
/// each part really uses: a UDP stand-in for the GPS receiver's serial link,
/// a shared-memory SPI bus (sim/spi_shm) the IMU answers as a peripheral, and
/// shared-memory I2C buses (sim/i2c_shm) the BMP390 and MMC5983MA answer on as
/// register-accurate parts. All four are
/// consumed by f16_flight_computer. Neither I2C part takes a rate parameter:
/// each converts at whatever ODR the flight computer programs into its
/// registers, which is the point of simulating the part instead of the
/// datasheet.
///
/// The GPS FMU's dynamics envelope is configured here rather than left at its
/// defaults, and unlike Scenario 17 the *realistic* setting is the
/// interesting one: an F-16 in trim pulls about 1 g, so u-blox dynModel 8
/// (airborne, <4 g) is the setting a firmware engineer would actually write.
/// On case 11 the receiver keeps its fix for all 200 s -- a whole flight
/// inside the envelope the rocket example exists to show biting. On case 12
/// the same setting takes the fix away entirely, and COCOM is *not* why:
/// COCOM needs 18 000 m AND 515 m/s, and 9.2 km is half its altitude
/// threshold. Rerun with --dyn-model -1 and the fix comes back at 610 m/s,
/// which makes case 12 the one flight in the NESC set that tells COCOM's AND
/// apart from an OR -- the rocket crosses both thresholds within seconds of
/// each other and cannot. See --dyn-model / --no-cocom.
///
/// Plant truth is logged so the flight computer's decoded fixes, IMU samples,
/// pressures and fields can be compared against it.

#include "ecos/algorithm/fixed_step_algorithm.hpp"
#include "ecos/logger/logger.hpp"
#include "ecos/structure/simulation_structure.hpp"

// Deliberately one of Ecos' *internal* headers (its src/ tree, put on this
// target's include path by CMakeLists.txt). Preflighting FMU extraction is only
// worth anything if it runs the same code Ecos will -- reimplementing the
// choice of archiver here would drift, and drift in a diagnostic is worse than
// no diagnostic. The Ecos version is pinned, so if upstream ever moves this
// header the build fails loudly rather than the check silently rotting.
#include "util/unzipper.hpp"

#include "Hemerion/mag/world_magnetic_model.h"

#include "Hemerion/imu/imu_types.h"

#include "environment.hpp"
#include "pacing.hpp"
#include "log_contract.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{

using hemerion::examples::dryden_low_altitude;
using hemerion::examples::DrydenAtAltitude;
using hemerion::examples::gps_velocity_model_from_option;
using hemerion::examples::gps_velocity_model_name;
using hemerion::examples::GpsErrorModel;
using hemerion::examples::GpsVelocityModel;
using hemerion::examples::kCorrelatedReceiver;
using hemerion::examples::kFeetToMetres;
using hemerion::examples::kWhiteReceiver;
using hemerion::examples::with_drawn_errors;
namespace log_contract = hemerion::examples::log_contract;
using hemerion::examples::parse_csv_doubles;

using hemerion::sensors::mag::to_body;
using hemerion::sensors::mag::WmmError;
using hemerion::sensors::mag::WmmField;
using hemerion::sensors::mag::WmmFieldBody;
using hemerion::sensors::mag::WorldMagneticModel;

// Compile-time defaults injected by CMakeLists.txt; both can be overridden on
// the command line, so an empty default (FMU not found at configure time) is
// not fatal until the run actually needs it.
#ifndef HEMERION_F16_FMU_PATH
#define HEMERION_F16_FMU_PATH ""
#endif
#ifndef HEMERION_GPS_FMU_PATH
#define HEMERION_GPS_FMU_PATH ""
#endif
#ifndef HEMERION_IMU_FMU_PATH
#define HEMERION_IMU_FMU_PATH ""
#endif
#ifndef HEMERION_BMP390_FMU_PATH
#define HEMERION_BMP390_FMU_PATH ""
#endif
#ifndef HEMERION_MMC5983MA_FMU_PATH
#define HEMERION_MMC5983MA_FMU_PATH ""
#endif

/// @brief A distinct, reproducible seed per sensor from one run seed.
///
/// Seeding every part with the same number would hand the barometer and the
/// magnetometer the same first draw -- a correlation between independent
/// parts that no real hardware has, and a coincidence a figure should never
/// rest on. A cheap integer hash (splitmix64's finaliser) decorrelates them
/// while keeping the whole run a function of the one number the user typed.
///
/// A run seed of 0 means "draw a fresh instrument", and stays 0 for every
/// sensor: the FMUs read 0 as "use std::random_device", which is what an
/// unseeded run has always done.
[[nodiscard]] inline int derived_seed(int run_seed, int sensor_index)
{
  if (run_seed == 0)
  {
    return 0;
  }
  std::uint64_t x =
      static_cast<std::uint64_t>(run_seed) + 0x9E3779B97F4A7C15ULL * static_cast<std::uint64_t>(sensor_index + 1);
  x ^= x >> 30U;
  x *= 0xBF58476D1CE4E5B9ULL;
  x ^= x >> 27U;
  x *= 0x94D049BB133111EBULL;
  x ^= x >> 31U;
  // Keep it positive and clear of 0, which the FMUs read as "unseeded".
  return static_cast<int>((x % 2147483646ULL) + 1ULL);
}

struct Options
{
  std::filesystem::path f16_fmu = HEMERION_F16_FMU_PATH;
  std::filesystem::path gps_fmu = HEMERION_GPS_FMU_PATH;
  std::filesystem::path imu_fmu = HEMERION_IMU_FMU_PATH;
  std::filesystem::path baro_fmu = HEMERION_BMP390_FMU_PATH;
  std::filesystem::path mag_fmu = HEMERION_MMC5983MA_FMU_PATH;
  // --gnc: run the flight computer's navigation side as an FMU in this process (sensor fusion step 10) instead of
  // leaving the buses to a separate f16_flight_computer. Its estimate goes to nav_csv_path.
  bool gnc = false;
  std::filesystem::path gnc_fmu = HEMERION_GNC_FMU_PATH;
  std::filesystem::path nav_csv_path = "results/nav_estimate.csv";
  std::filesystem::path csv_path = "results/f16_truth.csv";
  // Which NASA TM-2015-218675 check-case to fly. Both trim flyouts run to 200 s, the window their reference
  // trajectories in Aetherion's data/Atmos_1{1,2}_*/ are tabulated over. --case only sets defaults: see
  // kTrimCases below for what differs, and parse_args() for why an explicit --alt0 still wins.
  std::string check_case = "11";
  double stop_s = 200.0;
  // The trim condition, written out here rather than inherited from the FMU's parameter defaults. Those
  // defaults *are* check-case 11, but they carry the geodetic position rounded to four decimals
  // (36.0192 / -75.6744) where the published initial condition has six. At this latitude the difference is
  // roughly 4 m of northing -- larger than the 1.5 m per axis GpsNoiseModel injects, so it would show up in
  // the very error figure this example exists to produce. A scenario's initial conditions should also be
  // readable in the scenario rather than looked up in modelDescription.xml. Both check-cases start from the
  // same point on the same heading; only altitude and airspeed differ.
  double lat0_deg = 36.019167;  // Kitty Hawk, NC
  double lon0_deg = -75.674444;
  double alt0_ft = 10013.0;
  double vt0_fps = 565.685;    // 335.15 KTAS
  double heading0_deg = 45.0;  // north-east
  // Aetherion's value for both cases. The published trim states read -0.1718 (case 11) and -0.1706 (case 12);
  // the difference tilts the heading by ~0.002 and ~0.005 deg over 200 s, invisible against a participant
  // spread measured in tenths of a degree, and staying on Aetherion's value is what lets this run agree with
  // Aetherion's own standalone examples to millimetres.
  double roll0_deg = -0.172;
  double step_s = 0.1;           // communication step
  double gps_period_s = 0.1;     // NAV-PVT period: the GPS FMU's step-size hint (10 Hz), independent of step_s
  double imu_rate_hz = 100.0;    // IMU output data rate; the IMU FMU emits step * rate frames per step
  double realtime_factor = 0.0;  // 0 = run as fast as possible
  // How long the bus parts' FMUs hold the first step for the flight computer to
  // bring them up (their bring_up_timeout_s). 0 = do not hold.
  double bring_up_timeout_s = 30.0;
  // Receiver dynamics envelope. Both mechanisms are left in force, and the
  // setting is deliberately the same for both check-cases: it is a property
  // of the receiver bolted to the aircraft, not of the flight, and changing it
  // per case would hide the most interesting thing case 12 shows.
  //
  // dynModel 8 is "airborne, <4 g" -- the setting a firmware engineer would
  // actually write into a receiver on a fighter. Its platform envelope stops
  // navigation above 500 m/s.
  //
  // Case 11 (172 m/s, 3.05 km) sits far inside every limit: the receiver keeps
  // a fix for all 2001 epochs, which is what makes that run the cross-sensor
  // reference.
  //
  // Case 12 (610 m/s, 9.15 km) is past the platform's 500 m/s from t = 0, so
  // the receiver never reports a fix -- a Mach 2 aircraft with an airborne-
  // configured u-blox is flying without GPS. COCOM is *not* the reason: it
  // needs 18000 m AND 515 m/s, and 9.15 km is half the altitude threshold.
  // Rerun with --dyn-model -1 to take the platform envelope away and the fix
  // comes back, which is the one flight in the NESC set that tells COCOM's
  // AND apart from an OR -- the rocket crosses both thresholds within seconds
  // of each other and cannot.
  int dynamic_platform = 8;
  bool cocom_limits = true;
  double reacquisition_time_s = 2.0;
  // GPS error model: the FMU's default white-only receiver, or the realistic
  // time-correlated one (doc/sensor_models.rst). Off by default so the
  // receiver -- and every figure drawn from it -- stays the one this example
  // was verified with until the change is asked for.
  bool gps_correlated_errors = false;
  // The receiver's velocity error model: the FMU's default, per-axis Doppler, unless --gps-velocity
  // speed-course selects the model before 2026-11-19 (to reproduce a run made with it).
  GpsVelocityModel gps_velocity_model = GpsVelocityModel::kDoppler;
  // 0 = every sensor draws a fresh instrument, as an unseeded run always has.
  //
  // Any other value fixes every sensor's error stream: the sample a part produces
  // at a given simulation time is then identical run to run. With the parts
  // brought up before simulation time starts (--bring-up-timeout, on by default)
  // the flight computer's logs are too, values and row counts, as long as it
  // polls faster than the parts convert (Linux at --rtf 1, or slower); only the
  // arrival stamps (host_time_s, and the magnetometer's imu_part_time_s) vary.
  // Each part's own oscillator. 0,0 is the single perfect clock the FMUs shared
  // before this existed; see --sensor-clock.
  double sensor_clock_skew_ppm = 0.0;
  double sensor_clock_jitter_s = 0.0;
  // Date the World Magnetic Model is evaluated at. The epoch by default: its
  // coefficients are exact there and a fixed date keeps a run reproducible.
  double mag_date_year = hemerion::sensors::mag::WorldMagneticModel::kValidFromYear;
  // How long after closing an epoch the receiver delivers its solution. 0 is
  // the instantaneous receiver this example had before; see --gps-latency.
  double gps_latency_s = 0.0;
  int seed = 0;
  // Overrides the derived GPS seed, because this page's GPS figures were
  // published against particular values of it.
  // The part's full-scale range. Aircraft rates fall inside one count at the
  // launch-vehicle default, so an aircraft example should not really be flown
  // on it; it stays the default only because the published figures were
  // measured there. The flight computer must be given the same --imu-range.
  hemerion::sensors::imu::ImuRange imu_range = hemerion::sensors::imu::ImuRange::k2000DpsPm40G;
  int gps_seed = 0;  // 0 = nondeterministic; any other value reproduces the receiver's errors

  // The plant's environment (Aetherion >= 0.16.0). All zero is the calm,
  // standard day every published figure on these pages was measured on.
  double wind_north_mps = 0.0;
  double wind_east_mps = 0.0;
  double wind_down_mps = 0.0;
  double turbulence_w20_mps = 0.0;  // MIL-F-8785C W20 at 20 ft; 0 = no turbulence
  int turbulence_seed = 1;
  double atmosphere_delta_t_k = 0.0;
  double atmosphere_delta_p_pa = 0.0;
};

/// @brief The open-loop trim flyouts this example flies.
///
/// Both are "trim the aircraft at a point, then let it go for 200 s" from the
/// same place on the same heading, so the whole difference between them is an
/// altitude and an airspeed. Everything that makes case 12 interesting -- no
/// GPS fix, a barometer at the edge of its datasheet range --
/// follows from those two numbers rather than from any wiring change, which is
/// why it is a row here and not a second example.
struct TrimCase
{
  std::string_view id;
  std::string_view summary;
  double alt0_ft;
  double vt0_fps;
};

constexpr std::array<TrimCase, 2> kTrimCases = { {
    { "11", "subsonic trim flyout, 10 013 ft, Mach 0.52", 10013.0, 565.685 },
    // The published initial condition is 1414.200033 ft/s north and east; the airspeed is their
    // resultant (1999.9999 ft/s, Mach 2.01), computed the same way Aetherion's F16SupersonicTrim does.
    { "12", "supersonic trim flyout, 30 013 ft, Mach 2.01", 30013.0, 1414.200033 * std::numbers::sqrt2 },
} };

void print_usage()
{
  std::cout << "usage: f16_trim_cosim [--case 11|12] [--f16 <F16Plant.fmu>] [--gps <hemerion_gps_fmu.fmu>]\n"
               "                      [--imu <hemerion_imu_fmu.fmu>] [--baro <hemerion_bmp390_fmu.fmu>]\n"
               "                      [--mag <hemerion_mmc5983ma_fmu.fmu>] [--imu-rate <hz>]\n"
               "                      [--dyn-model <code>] [--no-cocom] [--reacq <s>]\n"
               "                      [--gps-errors white|correlated] [--gps-seed <n>]\n"
               "                      [--gps-velocity doppler|speed-course]\n"
               "                      [--wind <n,e,d>] [--turbulence <w20>] [--atmosphere <dT,dP>]\n"
               "                      [--lat0 <deg>] [--lon0 <deg>] [--alt0 <ft>] [--vt0 <ft/s>]\n"
               "                      [--heading0 <deg>] [--roll0 <deg>]\n"
               "                      [--stop <s>] [--step <s>] [--csv <file>] [--rtf <x>]\n"
               "\n"
               "  --case      NASA TM-2015-218675 check-case: 11 = subsonic trim flyout at 10 013 ft (default),\n"
               "              12 = supersonic trim flyout at 30 013 ft. Sets the defaults below; explicit\n"
               "              options still override them wherever they appear on the command line\n"
               "  --f16       path to Aetherion's F16Plant.fmu (default: configure-time location)\n"
               "  --gps       path to the packaged hemerion_gps_fmu.fmu (default: build-tree artifact)\n"
               "  --imu       path to the packaged hemerion_imu_fmu.fmu (default: build-tree artifact)\n"
               "  --baro      path to the packaged hemerion_bmp390_fmu.fmu (default: build-tree artifact;\n"
               "              no rate option -- the part converts at the ODR the flight computer programs)\n"
               "  --mag       path to the packaged hemerion_mmc5983ma_fmu.fmu (default: build-tree artifact;\n"
               "              no rate option either -- the part measures at the rate the flight computer\n"
               "              programs into Internal control 2, and on command during its bring-up)\n"
               "  --imu-rate  IMU output data rate [Hz] (default 100)\n"
               "  --dyn-model u-blox dynModel code for the receiver's platform model (default 8 = airborne <4 g,\n"
               "              which is what this aircraft is; it never trips, so the receiver holds a fix for\n"
               "              the whole run. -1 disables the platform envelope entirely)\n"
               "  --no-cocom  clear the COCOM export cut-off, as on an export-licensed receiver (default: in force,\n"
               "              so navigation output stops above 18000 m AND 515 m/s -- neither is approached here)\n"
               "  --reacq     re-acquisition hold-off after any limit trips [s] (default 2)\n"
               "  --gps-errors  white (default: the FMU's white-only receiver) or correlated: time-correlated\n"
               "              Gauss-Markov position/velocity errors and an optimistic reported accuracy\n"
               "  --gps-velocity  doppler (default, the FMU's: independent per-axis NED velocity\n"
               "              errors, 0.05/0.05/0.10 m/s) or speed-course (the earlier speed and course\n"
               "              errors, to reproduce a run made before 2026-11-19). Positions are the\n"
               "              same under either; only the velocity fields differ\n"
               "  --imu-range  IMU full scale in deg/s: 250, 500 or 2000 (default 2000, the launch-vehicle\n"
               "              part). Pass the same value to f16_flight_computer -- sensitivity is not\n"
               "              on the wire, so both ends must be configured alike\n"
               "  --gps-latency  receiver processing latency [s] (default 0). A real receiver\n"
               "              delivers an epoch's solution 50-200 ms after closing it; at the\n"
               "              trim speed that is 9-34 m of position error along the velocity\n"
               "              vector, systematic and unaveragable. It is what delayed-measurement\n"
               "              handling in a filter exists for\n"
               "  --mag-date  date for the World Magnetic Model [decimal year] (default 2025.0, the\n"
               "              model epoch, where its coefficients are exact and a run stays\n"
               "              reproducible). Must lie in [2025.0, 2030.0]: the model is predictive\n"
               "              and is refused outside its window rather than extrapolated\n"
               "  --sensor-clock  <skew_ppm>,<jitter_s>: give each sensor its own oscillator (default 0,0,\n"
               "              one perfect clock shared by every part). skew is a rate error drawn once\n"
               "              per part and accumulates; jitter is per-sample and does not. Each part\n"
               "              draws its own from --seed, so one magnitude gives several different\n"
               "              clocks -- which is the point\n"
               "  --seed      seed every sensor's error model: each part then produces the same\n"
               "              sample at a given simulation time run to run, and with the parts\n"
               "              brought up before t = 0 (--bring-up-timeout) the flight computer\n"
               "              logs the same values; only arrival stamps vary\n"
               "              (default 0 = each part is a fresh draw)\n"
               "  --bring-up-timeout  how long the IMU, BMP390 and MMC5983MA FMUs hold the first step\n"
               "              for the flight computer to bring them up, so every bring-up command\n"
               "              takes effect at t = 0 [s] (default 30; 0 = do not hold, and the\n"
               "              sampling phase then depends on when the flight computer started)\n"
               "  --gps-seed  override just the receiver's seed (default: derived from --seed)\n"
               "  --wind      steady wind as north,east,down in m/s (default calm); the velocity of the air\n"
               "  --turbulence  MIL-F-8785C W20 wind speed at 20 ft in m/s: 0 = off (default), ~5 light,\n"
               "              ~15 moderate. Sets the Dryden sigmas and scale lengths for the trim altitude\n"
               "  --turbulence-seed  turbulence RNG seed (default 1); one seed is one realisation\n"
               "  --atmosphere  non-standard day as deltaT_K,deltaP_sl_Pa (default 0,0 = the ISA)\n"
               "  --lat0 --lon0  trim position [deg] (default 36.019167 / -75.674444, Kitty Hawk NC)\n"
               "  --alt0      trim altitude [ft] (default 10013, or 30013 for --case 12)\n"
               "  --vt0       trim true airspeed [ft/s] (default 565.685 = 335.15 KTAS, or 2000 for --case 12)\n"
               "  --heading0 --roll0  trim attitude [deg] (default 45 / -0.172)\n"
               "  --stop      simulation stop time [s] (default 200 = the reference trajectory's window)\n"
               "  --step      communication step size [s] (default 0.1)\n"
               "  --gps-period  NAV-PVT period [s] (default 0.1: the 10 Hz the estimator is designed for). A whole\n"
               "              number of steps, and independent of --step, so a finer step does not make a faster\n"
               "              receiver; pass the same to the flight computer as --fix-period\n"
               "  --csv       plant truth output CSV (default results/f16_truth.csv)\n"
               "  --rtf       real-time factor pacing, e.g. 1 = wall-clock speed; 0 = unpaced (default)\n"
               "  --gnc       load hemerion_gnc_fmu.fmu as the bus master instead of waiting for f16_flight_computer:\n"
               "              the on-target drivers and the navigation filter run in this process, in lockstep,\n"
               "              and the estimate is written to --nav-csv (default results/nav_estimate.csv).\n"
               "              Do not start f16_flight_computer as well: both would master the same buses\n"
               "  --gnc-fmu   path to the packaged hemerion_gnc_fmu.fmu (default: build-tree artifact)\n";
}

// The options that take a value, paired with what to do with it. A table rather than a chain
// of `arg == "--x" && (value = next())`: an assignment inside a condition reads as a
// comparison, and repeating the form once per option made adding one a copy-paste exercise.
// Captureless lambdas convert to the plain function pointer, so the table is constexpr.
struct ValueOption
{
  std::string_view name;
  void (*apply)(Options&, const char*);
};

constexpr std::array<ValueOption, 35> kValueOptions = { {
    // Only records the choice; the case's defaults were applied in parse_args()'s first pass.
    { "--case", [](Options& o, const char* v) { o.check_case = v; } },
    { "--f16", [](Options& o, const char* v) { o.f16_fmu = v; } },
    { "--gps", [](Options& o, const char* v) { o.gps_fmu = v; } },
    { "--imu", [](Options& o, const char* v) { o.imu_fmu = v; } },
    { "--baro", [](Options& o, const char* v) { o.baro_fmu = v; } },
    { "--mag", [](Options& o, const char* v) { o.mag_fmu = v; } },
    { "--imu-rate", [](Options& o, const char* v) { o.imu_rate_hz = std::stod(v); } },
    { "--dyn-model", [](Options& o, const char* v) { o.dynamic_platform = std::stoi(v); } },
    { "--reacq", [](Options& o, const char* v) { o.reacquisition_time_s = std::stod(v); } },
    { "--gps-errors",
      [](Options& o, const char* v) {
        const std::string model(v);
        if (model != "white" && model != "correlated")
        {
          throw std::invalid_argument("--gps-errors takes 'white' or 'correlated', not '" + model + "'");
        }
        o.gps_correlated_errors = (model == "correlated");
      } },
    { "--gps-velocity",
      [](Options& o, const char* v) {
        if (!gps_velocity_model_from_option(v, o.gps_velocity_model))
        {
          throw std::invalid_argument("--gps-velocity takes 'doppler' or 'speed-course', not '" + std::string(v) + "'");
        }
      } },
    { "--seed", [](Options& o, const char* v) { o.seed = std::stoi(v); } },
    { "--mag-date",
      [](Options& o, const char* v) {
        o.mag_date_year = std::stod(v);
        // Rejected here rather than 200 steps in: the model refuses dates
        // outside its window, so a bad one is a user error with a message.
        if (!WorldMagneticModel::covers(o.mag_date_year))
        {
          throw std::invalid_argument("--mag-date must lie in the field model\'s validity "
                                      "window [2025.0, 2030.0]; it is predictive, not extrapolated");
        }
      } },
    { "--sensor-clock",
      [](Options& o, const char* v) {
        std::array<double, 2> clock{};
        parse_csv_doubles(v, clock, "--sensor-clock", "skew_ppm,jitter_s, e.g. 50,200e-6");
        o.sensor_clock_skew_ppm = clock[0];
        o.sensor_clock_jitter_s = clock[1];
      } },
    { "--imu-range",
      [](Options& o, const char* v) {
        if (!hemerion::sensors::imu::imu_range_from_name(v, o.imu_range))
        {
          throw std::invalid_argument("--imu-range takes 250, 500 or 2000 (deg/s)");
        }
      } },
    { "--gps-seed", [](Options& o, const char* v) { o.gps_seed = std::stoi(v); } },
    { "--gps-latency",
      [](Options& o, const char* v) {
        o.gps_latency_s = std::stod(v);
        if (o.gps_latency_s < 0.0)
        {
          throw std::invalid_argument("--gps-latency cannot be negative: a receiver delivers a "
                                      "solution after the epoch it describes, not before");
        }
      } },
    { "--wind",
      [](Options& o, const char* v) {
        // north,east,down in m/s -- the velocity *of the air*, NED, which is
        // Aetherion's wind.* convention and the sign of out.v_*_m_s.
        double ned[3] = { 0.0, 0.0, 0.0 };
        parse_csv_doubles(v, ned, "--wind", "north,east,down in m/s, e.g. 10,0,0");
        o.wind_north_mps = ned[0];
        o.wind_east_mps = ned[1];
        o.wind_down_mps = ned[2];
      } },
    { "--turbulence", [](Options& o, const char* v) { o.turbulence_w20_mps = std::stod(v); } },
    { "--turbulence-seed", [](Options& o, const char* v) { o.turbulence_seed = std::stoi(v); } },
    { "--atmosphere",
      [](Options& o, const char* v) {
        // deltaT_K,deltaP_sl_Pa -- the two numbers that turn the book's day
        // into a real one.
        double offsets[2] = { 0.0, 0.0 };
        parse_csv_doubles(v, offsets, "--atmosphere", "deltaT_K,deltaP_sl_Pa, e.g. 20,-1000");
        o.atmosphere_delta_t_k = offsets[0];
        o.atmosphere_delta_p_pa = offsets[1];
      } },
    { "--lat0", [](Options& o, const char* v) { o.lat0_deg = std::stod(v); } },
    { "--lon0", [](Options& o, const char* v) { o.lon0_deg = std::stod(v); } },
    { "--alt0", [](Options& o, const char* v) { o.alt0_ft = std::stod(v); } },
    { "--vt0", [](Options& o, const char* v) { o.vt0_fps = std::stod(v); } },
    { "--heading0", [](Options& o, const char* v) { o.heading0_deg = std::stod(v); } },
    { "--roll0", [](Options& o, const char* v) { o.roll0_deg = std::stod(v); } },
    { "--stop", [](Options& o, const char* v) { o.stop_s = std::stod(v); } },
    { "--step", [](Options& o, const char* v) { o.step_s = std::stod(v); } },
    { "--gps-period", [](Options& o, const char* v) { o.gps_period_s = std::stod(v); } },
    { "--csv", [](Options& o, const char* v) { o.csv_path = v; } },
    { "--rtf", [](Options& o, const char* v) { o.realtime_factor = std::stod(v); } },
    { "--bring-up-timeout", [](Options& o, const char* v) { o.bring_up_timeout_s = std::stod(v); } },
    { "--gnc-fmu", [](Options& o, const char* v) { o.gnc_fmu = v; } },
    { "--nav-csv", [](Options& o, const char* v) { o.nav_csv_path = v; } },
} };

bool parse_args(int argc, char** argv, Options& options)
{
  // A check-case is a set of defaults, so it is applied before anything else on
  // the command line regardless of where --case appears. Applying it in order
  // would make `--alt0 25000 --case 12` silently discard the --alt0.
  for (int i = 1; i + 1 < argc; ++i)
  {
    if (std::string_view(argv[i]) != "--case")
    {
      continue;
    }
    const auto trim_case = std::ranges::find(kTrimCases, std::string_view(argv[i + 1]), &TrimCase::id);
    if (trim_case == kTrimCases.end())
    {
      std::cerr << "unknown check-case: " << argv[i + 1] << " (this example flies the trim flyouts, 11 and 12; "
                << "the autopilot cases 13.x are examples/f16_autopilot_ecos)\n";
      return false;
    }
    options.alt0_ft = trim_case->alt0_ft;
    options.vt0_fps = trim_case->vt0_fps;
  }

  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h")
    {
      print_usage();
      return false;
    }
    // The options that take no value, so they cannot live in the table above.
    if (arg == "--no-cocom")
    {
      options.cocom_limits = false;
      continue;
    }
    if (arg == "--gnc")
    {
      options.gnc = true;
      continue;
    }

    const auto option = std::ranges::find(kValueOptions, arg, &ValueOption::name);
    // Same two rejections the else-if chain made, and the same message: an option nobody
    // knows, or a known one standing at the end of argv with no value behind it.
    if (option == kValueOptions.end() || i + 1 >= argc)
    {
      std::cerr << "unknown or incomplete argument: " << arg << "\n";
      print_usage();
      return false;
    }
    // A value the option cannot take -- a word where a number was expected,
    // a model name that is not one -- is a usage error, not a crash: the
    // table's lambdas throw (std::stoi/stod on their own, --gps-errors
    // deliberately), and an exception escaping here would terminate the
    // process with no message at all.
    try
    {
      option->apply(options, argv[++i]);
    }
    catch (const std::exception& ex)
    {
      std::cerr << "bad value for " << arg << ": " << ex.what() << "\n";
      print_usage();
      return false;
    }
  }
  // The GPS FMU is stepped once per NAV-PVT period, and Ecos steps a model only
  // on base-step boundaries, so the period must be a whole number of steps. It
  // is an option of its own rather than the step itself so that a finer step --
  // what a manoeuvring case wants for the IMU -- does not quietly make a 100 Hz
  // receiver; the flight computer's --fix-period has to match it either way.
  const double steps_per_fix = options.gps_period_s / options.step_s;
  if (!(options.step_s > 0.0) || steps_per_fix < 1.0 - 1e-9 ||
      std::fabs(steps_per_fix - std::round(steps_per_fix)) > 1e-6)
  {
    std::cerr << "--gps-period " << options.gps_period_s << " must be a positive whole number of --step "
              << options.step_s << " s steps\n";
    return false;
  }
  return true;
}
/// @brief Which external archiver Ecos will spawn to unpack an .fmu.
///
/// Mirrors ecos::detail::make_args(): on Windows it uses `unzip` when SHELL
/// names a bash and `tar` otherwise; elsewhere it is always `unzip`. Only used
/// to word the diagnostic below -- the check itself calls Ecos' own code.
[[nodiscard]] const char* ecos_archiver()
{
#if defined(_WIN32)
  // std::getenv is flagged deprecated by the Windows SDK headers (in favour of _dupenv_s) purely as an MSVC CRT
  // "insecure function" nag, not a real portability issue -- std::getenv is the standard, portable way to do this.
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#elif defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
  const char* shell = std::getenv("SHELL");
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif
  return (shell != nullptr && std::string(shell).find("bash") != std::string::npos) ? "unzip" : "tar";
#else
  return "unzip";
#endif
}

/// @brief Proves an .fmu can actually be unpacked before the run starts.
///
/// Ecos does not link a zip library: it shells out to `tar` or `unzip` and
/// reports a failure as "Failed to unzip ... to tempdir", which says nothing
/// about *why*. The two ways it goes wrong on a developer machine are both
/// environmental and both invisible from that message:
///
/// * Git for Windows puts a GNU `tar` on PATH ahead of the `tar.exe` shipped in
///   System32 (bsdtar). GNU tar reads a leading `C:` as an rsh-style *host*, so
///   every absolute Windows path fails with "Cannot connect to C: resolve
///   failed".
/// * Ecos switches to `unzip` when SHELL names a bash -- but Git for Windows
///   does not ship `unzip`, so running from Git Bash picks a program that is
///   not there.
///
/// Rather than infer either from PATH, this extracts a real archive with Ecos'
/// own unzip() into a temporary directory and reports what to do if that fails.
///
/// @param archive An .fmu that is known to exist.
/// @return True if extraction succeeded.
[[nodiscard]] bool preflight_fmu_extraction(const std::filesystem::path& archive)
{
  std::error_code ec;
  const std::filesystem::path probe_dir =
      std::filesystem::temp_directory_path(ec) /
      ("hemerion_unzip_probe_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  if (ec || !std::filesystem::create_directories(probe_dir, ec) || ec)
  {
    // Not being able to make a temp directory is a different problem, and Ecos
    // is about to hit it too -- let it report that one itself.
    return true;
  }

  const bool extracted = ecos::unzip(archive, probe_dir);
  std::filesystem::remove_all(probe_dir, ec);
  if (extracted)
  {
    return true;
  }

  const std::string archiver = ecos_archiver();
  std::cerr << "error: cannot unpack " << archive.string() << "\n"
            << "       Ecos unpacks every .fmu by spawning '" << archiver
            << "'; that call failed before the simulation started.\n";
  if (archiver == "tar")
  {
    std::cerr << "       Most likely a GNU tar (Git for Windows' usr\\bin) is ahead of Windows' own\n"
                 "       tar on PATH. GNU tar reads the leading 'C:' of an absolute path as a remote\n"
                 "       host -- 'Cannot connect to C: resolve failed'. Put C:\\Windows\\System32\n"
                 "       first on PATH so the bundled bsdtar wins:\n"
                 "           set PATH=C:\\Windows\\System32;%PATH%\n";
  }
  else
  {
    std::cerr << "       Ecos picks 'unzip' over 'tar' whenever SHELL names a bash, and Git for\n"
                 "       Windows does not ship an unzip. Either install one, or clear SHELL for\n"
                 "       this process so Ecos falls back to tar.\n";
  }
  return false;
}

/// @brief Records the run's configuration next to its truth log.
///
/// A figure that does not say which configuration produced it will eventually
/// be read as if it came from the other one -- and with this example the two
/// differ on whether the GPS reports anything at all, so the misreading is
/// guaranteed rather than merely possible. plot_results.py picks this file up
/// and stamps the receiver settings onto every figure it draws, so a stray PNG
/// still carries its own provenance.
///
/// Written as `<truth log stem>.config` beside the CSV, in trivial key=value
/// lines: it is read by one script and by humans, and nothing here justifies a
/// parser.
void write_run_config(const std::filesystem::path& csv_path, const Options& options)
{
  std::filesystem::path config_path = csv_path;
  config_path.replace_extension(".config");
  std::ofstream out(config_path);
  if (!out)
  {
    // Losing the provenance stamp must not lose the run.
    std::cerr << "warning: cannot write " << config_path.string() << "; figures will be unlabelled\n";
    return;
  }
  // The field the run is driven with, recorded so the analysis reads what the
  // model produced instead of carrying a second copy of it. A figure that turns
  // a magnetic heading into a true one needs this declination; computing it
  // twice, in two languages, is how the two quietly stop agreeing.
  double field_declination_deg = 0.0;
  double field_inclination_deg = 0.0;
  double field_intensity_ut = 0.0;
  WmmField initial_field;
  if (WorldMagneticModel::field_ned(
          options.lat0_deg, options.lon0_deg, options.alt0_ft * kFeetToMetres, options.mag_date_year, initial_field) ==
      WmmError::kNone)
  {
    field_declination_deg = initial_field.declination_deg();
    field_inclination_deg = initial_field.inclination_deg();
    field_intensity_ut = initial_field.intensity_nt() * 1e-3;
  }
  // Written in full so a figure can be checked against the model that made it.
  const GpsErrorModel& receiver = options.gps_correlated_errors ? kCorrelatedReceiver : kWhiteReceiver;
  out << "check_case=" << options.check_case << "\n"
      << "dynamic_platform=" << options.dynamic_platform << "\n"
      << "cocom_limits_enabled=" << (options.cocom_limits ? 1 : 0) << "\n"
      << "reacquisition_time_s=" << options.reacquisition_time_s << "\n"
      << "gps_error_model=" << receiver.name << "\n"
      << "seed=" << options.seed << "\n"
      << "mag_date_year=" << options.mag_date_year << "\n"
      << log_contract::kGpsLatencyKey << '=' << options.gps_latency_s << "\n"
      << "mag_declination_deg=" << field_declination_deg << "\n"
      << "mag_inclination_deg=" << field_inclination_deg << "\n"
      << "mag_intensity_ut=" << field_intensity_ut << "\n"
      << "sensor_clock_skew_ppm=" << options.sensor_clock_skew_ppm << "\n"
      << "sensor_clock_jitter_s=" << options.sensor_clock_jitter_s << "\n"
      << "imu_gyro_lsb_per_dps=" << hemerion::sensors::imu::imu_scale_for(options.imu_range).gyro_lsb_per_dps << "\n"
      << "gps_seed=" << options.gps_seed << "\n"
      << "gps_horizontal_pos_noise_m=" << receiver.horizontal_pos_noise_m << "\n"
      << "gps_vertical_pos_noise_m=" << receiver.vertical_pos_noise_m << "\n"
      << "gps_speed_noise_mps=" << receiver.speed_noise_mps << "\n"
      << "gps_course_noise_deg=" << receiver.course_noise_deg << "\n"
      << "gps_horizontal_pos_correlated_m=" << receiver.horizontal_pos_correlated_m << "\n"
      << "gps_vertical_pos_correlated_m=" << receiver.vertical_pos_correlated_m << "\n"
      << "gps_position_correlation_time_s=" << receiver.position_correlation_time_s << "\n"
      << "gps_speed_correlated_mps=" << receiver.speed_correlated_mps << "\n"
      << "gps_course_correlated_deg=" << receiver.course_correlated_deg << "\n"
      << "gps_velocity_correlation_time_s=" << receiver.velocity_correlation_time_s << "\n"
      << "gps_accuracy_scale=" << receiver.accuracy_scale << "\n"
      << "gps_vertical_speed_noise_mps=" << receiver.vertical_speed_noise_mps << "\n"
      << "gps_vertical_speed_correlated_mps=" << receiver.vertical_speed_correlated_mps << "\n"
      << "gps_velocity_error_model=" << gps_velocity_model_name(options.gps_velocity_model) << "\n"
      << "gps_doppler_north_noise_mps=" << receiver.doppler_north_noise_mps << "\n"
      << "gps_doppler_east_noise_mps=" << receiver.doppler_east_noise_mps << "\n"
      << "gps_doppler_down_noise_mps=" << receiver.doppler_down_noise_mps << "\n"
      << "wind_north_mps=" << options.wind_north_mps << "\n"
      << "wind_east_mps=" << options.wind_east_mps << "\n"
      << "wind_down_mps=" << options.wind_down_mps << "\n"
      << "turbulence_w20_mps=" << options.turbulence_w20_mps << "\n"
      << "turbulence_seed=" << options.turbulence_seed << "\n"
      << "atmosphere_deltaT_K=" << options.atmosphere_delta_t_k << "\n"
      << "atmosphere_deltaP_sl_Pa=" << options.atmosphere_delta_p_pa
      << "\n"
      // The frame origin at full precision: six significant digits put it on an 11 m grid, and the flight
      // computer, the GNC FMU, Aetherion's replay and compare_navigation.py must all build the same frame.
      << std::setprecision(std::numeric_limits<double>::max_digits10) << log_contract::kLat0Key << '='
      << options.lat0_deg << "\n"
      << log_contract::kLon0Key << '=' << options.lon0_deg << "\n"
      << log_contract::kAlt0FtKey << '=' << options.alt0_ft << "\n"
      << std::setprecision(6) << "vt0_fps=" << options.vt0_fps << "\n"
      << "heading0_deg=" << options.heading0_deg << "\n"
      << "roll0_deg=" << options.roll0_deg << "\n"
      << "step_s=" << options.step_s << "\n"
      << "gps_period_s=" << options.gps_period_s << "\n"
      << "stop_s=" << options.stop_s << "\n"
      << "imu_rate_hz=" << options.imu_rate_hz << "\n"
      << log_contract::kRealtimeFactorKey << '=' << options.realtime_factor << "\n";
}

/// @brief Appends the plant's state at the start of the run to the sidecar.
///
/// Sensor fusion step 10 closes the loop before step 11 brings an alignment,
/// so the flight computer's filter has to be told where it starts and how it
/// is pointing: this is that hand-over, and it is labelled a stand-in in the
/// contract header. Read off the initialised simulation -- the same values
/// the truth log's first row carries -- at full precision, since the frame
/// and the initial state are built from them.
void append_initial_state(const std::filesystem::path& csv_path, ecos::simulation& sim)
{
  std::filesystem::path config_path = csv_path;
  config_path.replace_extension(".config");
  std::ofstream out(config_path, std::ios::app);
  if (!out)
  {
    std::cerr << "warning: cannot append the initial state to " << config_path.string()
              << "; the flight computer's navigation filter will not start\n";
    return;
  }
  const auto value = [&sim](const char* name) {
    auto* property = sim.get_real_property(name);
    if (property == nullptr)
    {
      throw std::runtime_error(std::string("no such real variable: ") + name);
    }
    return property->get_value();
  };
  out << std::setprecision(std::numeric_limits<double>::max_digits10) << log_contract::kInitTimeKey << '=' << sim.time()
      << "\n"
      << log_contract::kInitLatKey << '=' << value("f16::out.lat_deg") << "\n"
      << log_contract::kInitLonKey << '=' << value("f16::out.lon_deg") << "\n"
      << log_contract::kInitAltKey << '=' << value("f16::out.alt_m") << "\n"
      << log_contract::kInitVNorthKey << '=' << value("f16::out.v_north_m_s") << "\n"
      << log_contract::kInitVEastKey << '=' << value("f16::out.v_east_m_s") << "\n"
      << log_contract::kInitVDownKey << '=' << value("f16::out.v_down_m_s") << "\n"
      << log_contract::kInitYawKey << '=' << value("f16::out.yaw_rad") << "\n"
      << log_contract::kInitPitchKey << '=' << value("f16::out.pitch_rad") << "\n"
      << log_contract::kInitRollKey << '=' << value("f16::out.roll_rad") << "\n";
}

/// @brief Truth log, written by the host rather than by Ecos' ``csv_writer``.
///
/// ``csv_writer`` formats every real with a default-configured ostringstream:
/// six decimal places. For metres that is sub-micron and perfectly fine, but
/// geodetic position is an angle, and six decimals of an angle is a length on
/// the ground -- which one depends on the unit. In **radians** the sixth
/// decimal was 6.4 m, and it swamped the 1.5 m per axis GpsNoiseModel
/// injects: the decoded-fix error figure was a picture of the log's own
/// rounding, sitting at 2.8 m RMS, exactly
/// sqrt(1.5^2 + (1.5^2 + (6.37/sqrt(12))^2)).
///
/// In **degrees** (Aetherion >= 0.13.0) the same sixth decimal is 0.11 m, so
/// the quantisation is 3.2 cm RMS and inflates the horizontal error figure by
/// 0.02%. This class is therefore no longer load-bearing for those numbers,
/// and is kept because the reason for it never rested on the size of the
/// error: the plant's state should reach the file intact, and a reference a
/// measurement is judged against should not carry avoidable noise of its
/// own.
///
/// The host already reads these properties every step for the specific-force
/// computation, so writing the row itself costs nothing and puts the format
/// under our control. The header and separator deliberately match
/// ``csv_writer``'s so plot_results.py and verify_trajectory.py need no
/// special case.
class TruthLogger
{
public:
  /// @param path            Destination CSV; parent directories are created.
  /// @param sim             Loaded simulation to read properties from.
  /// @param real_variables  Ecos identifiers of the reals to log, in order.
  /// @param bool_variables  Ecos identifiers of the booleans to log, in order.
  TruthLogger(const std::filesystem::path& path,
              const ecos::simulation& sim,
              const std::vector<std::string>& real_variables,
              const std::vector<std::string>& bool_variables)
  {
    if (path.has_parent_path())
    {
      std::filesystem::create_directories(path.parent_path());
    }
    out_.open(path);
    if (!out_)
    {
      throw std::runtime_error("cannot open " + path.string() + " for writing");
    }
    // Round-trip precision: the point of this class is that nothing is lost
    // between the plant's state and the file.
    out_ << std::setprecision(std::numeric_limits<double>::max_digits10);

    // ecos::variable_identifier is constructible from const char* but not from
    // std::string, hence the c_str(). A name the simulation does not know
    // yields a null property, which would only show up as a crash on the first
    // row -- name it here instead.
    out_ << "iterations, time";
    for (const std::string& name : real_variables)
    {
      auto* property = sim.get_real_property(name.c_str());
      if (property == nullptr)
      {
        throw std::runtime_error("no such real variable to log: " + name);
      }
      reals_.push_back(property);
      out_ << ", " << name << "[REAL]";
    }
    for (const std::string& name : bool_variables)
    {
      auto* property = sim.get_bool_property(name.c_str());
      if (property == nullptr)
      {
        throw std::runtime_error("no such boolean variable to log: " + name);
      }
      bools_.push_back(property);
      out_ << ", " << name << "[BOOL]";
    }
    out_ << "\n";
  }

  /// Appends one communication point.
  void write_row(std::uint64_t iterations, double time_s)
  {
    out_ << iterations << ", " << time_s;
    for (const auto* property : reals_)
    {
      out_ << ", " << property->get_value();
    }
    for (const auto* property : bools_)
    {
      out_ << ", " << (property->get_value() ? 1 : 0);
    }
    out_ << "\n";
  }

private:
  std::ofstream out_;
  std::vector<ecos::property_t<double>*> reals_;
  std::vector<ecos::property_t<bool>*> bools_;
};

/// @brief The GNC FMU's estimate, written as nav_estimate.csv.
///
/// The FMU names its state and sigma outputs after the columns of
/// log_contract::kNavEstimateHeader, so this writes the same file the
/// separate flight computer writes with --nav-config, and
/// compare_navigation.py reads either. A row is written only when the
/// estimate's time moved: the estimate is per IMU sample, a step may carry
/// none.
class NavLogger
{
public:
  NavLogger(const std::filesystem::path& path, const ecos::simulation& sim)
  {
    if (path.has_parent_path())
    {
      std::filesystem::create_directories(path.parent_path());
    }
    out_.open(path);
    if (!out_)
    {
      throw std::runtime_error("cannot open " + path.string() + " for writing");
    }
    out_ << log_contract::kNavEstimateHeader << '\n' << std::setprecision(10);
    const std::string header(log_contract::kNavEstimateHeader);
    std::size_t begin = 0;
    while (begin <= header.size())
    {
      const std::size_t end = std::min(header.find(',', begin), header.size());
      const std::string column = header.substr(begin, end - begin);
      const std::string name = "gnc::" + (column == "t_s" ? std::string("nav_time_s") : column);
      auto* property = sim.get_real_property(name.c_str());
      if (property == nullptr)
      {
        throw std::runtime_error("the GNC FMU has no output " + name);
      }
      columns_.push_back(property);
      begin = end + 1;
    }
  }

  /// Appends the estimate if it moved since the last row.
  void write_row()
  {
    const double t = columns_.front()->get_value();
    if (!(t > last_time_s_))
    {
      return;
    }
    last_time_s_ = t;
    const char* separator = "";
    for (const auto* property : columns_)
    {
      out_ << separator << property->get_value();
      separator = ",";
    }
    out_ << '\n';
  }

private:
  std::ofstream out_;
  std::vector<ecos::property_t<double>*> columns_;
  double last_time_s_ = -std::numeric_limits<double>::infinity();
};

/// The GNC FMU's counters, for the console and, as key=value lines, in
/// nav_summary.txt beside the estimate: the FMU keeps no per-update log, so
/// this is where scripts/run_navigation_batch.py reads the NIS means from.
void print_gnc_summary(const ecos::simulation& sim, const std::filesystem::path& nav_csv)
{
  const auto count = [&sim](const char* name) { return sim.get_int_property(name)->get_value(); };
  const auto real = [&sim](const char* name) { return sim.get_real_property(name)->get_value(); };
  const std::filesystem::path summary_path = nav_csv.parent_path() / "nav_summary.txt";
  std::ofstream summary(summary_path);
  if (!summary)
  {
    throw std::runtime_error("cannot open " + summary_path.string() + " for writing");
  }
  summary << std::setprecision(10);
  for (const std::string name : { "imu_samples",
                                  "gnss_fixes",
                                  "baro_samples",
                                  "updates_applied",
                                  "updates_rejected",
                                  "updates_too_old",
                                  "rewinds" })
  {
    summary << name << '=' << count(("gnc::" + name).c_str()) << '\n';
  }
  for (const std::string name :
       { "gnss_delay_max_s", "nis_mean_gnss_position", "nis_mean_gnss_velocity", "nis_mean_baro" })
  {
    summary << name << '=' << real(("gnc::" + name).c_str()) << '\n';
  }
  std::cout << "[cosim] gnc: " << count("gnc::imu_samples") << " IMU samples, " << count("gnc::gnss_fixes")
            << " 3D fixes, " << count("gnc::baro_samples") << " baro conversions; " << count("gnc::updates_applied")
            << " updates applied, " << count("gnc::updates_rejected") << " refused, " << count("gnc::updates_too_old")
            << " too old, " << count("gnc::rewinds") << " by rewind (latest by " << real("gnc::gnss_delay_max_s")
            << " s)\n"
            << "[cosim] gnc: mean NIS GNSS position " << real("gnc::nis_mean_gnss_position") << " (3), velocity "
            << real("gnc::nis_mean_gnss_velocity") << " (3), baro " << real("gnc::nis_mean_baro") << " (1)\n"
            << "[cosim] gnc: estimate written to " << nav_csv.string() << ", counters to " << summary_path.string()
            << "\n";
}

/// The gyro full scale in deg/s, as the GNC FMU's imu_range_dps parameter takes it.
int imu_range_dps(hemerion::sensors::imu::ImuRange range)
{
  switch (range)
  {
    case hemerion::sensors::imu::ImuRange::k250DpsPm16G:
      return 250;
    case hemerion::sensors::imu::ImuRange::k500DpsPm16G:
      return 500;
    case hemerion::sensors::imu::ImuRange::k2000DpsPm40G:
      break;
  }
  return 2000;
}

}  // namespace

int main(int argc, char** argv)
{
  // 1 ms scheduler ticks on Windows for the whole run: this process hosts the sensor FMUs, whose bus service
  // threads back off with sub-millisecond sleeps. A no-op elsewhere. See pacing.hpp.
  const hemerion::examples::ScopedTimerResolution timer_resolution;
  Options options;
  if (!parse_args(argc, argv, options))
  {
    return EXIT_FAILURE;
  }

  for (const auto& [label, path] : { std::pair{ "f16", options.f16_fmu },
                                     std::pair{ "gps", options.gps_fmu },
                                     std::pair{ "imu", options.imu_fmu },
                                     std::pair{ "baro", options.baro_fmu },
                                     std::pair{ "mag", options.mag_fmu },
                                     std::pair{ "gnc", options.gnc ? options.gnc_fmu : options.mag_fmu } })
  {
    if (path.empty() || !std::filesystem::exists(path))
    {
      std::cerr << "error: " << label << " FMU not found at '" << path.string() << "' -- pass --" << label << "\n";
      return EXIT_FAILURE;
    }
  }

  // All four archives take the same extraction path, so one probe settles it.
  // Cheapest to use our own GPS FMU: it is small and always in the build tree.
  if (!preflight_fmu_extraction(options.gps_fmu))
  {
    return EXIT_FAILURE;
  }

  ecos::log::set_logging_level(ecos::log::level::info);

  try
  {
    ecos::simulation_structure ss;
    // Deliberately the string-URI overload: ecos' std::filesystem::path overload runs the path through
    // std::filesystem::relative(), which yields an empty path on Windows when the FMU sits on a different
    // drive than the working directory. The file resolver handles absolute path strings as-is.
    ss.add_model("f16", options.f16_fmu.string());
    ss.add_model("gps", options.gps_fmu.string(), options.gps_period_s);  // NAV-PVT period, not the base step
    ss.add_model("imu", options.imu_fmu.string());
    ss.add_model("baro", options.baro_fmu.string());
    ss.add_model("mag", options.mag_fmu.string());
    if (options.gnc)
    {
      // Last, and stepped last (see the algorithm below): it attaches to the parts' buses in its own
      // exit_initialisation_mode, after theirs has created them, and each step reads what they produced in it.
      ss.add_model("gnc", options.gnc_fmu.string());
      // The initial state hand-over: the plant's state, read by the FMU once at initialisation and never again --
      // the stand-in for alignment (step 11). Heading comes from here, never from the GNSS course.
      for (const auto& [from, to] : { std::pair{ "f16::out.lat_deg", "gnc::init_lat_deg" },
                                      std::pair{ "f16::out.lon_deg", "gnc::init_lon_deg" },
                                      std::pair{ "f16::out.alt_m", "gnc::init_alt_m" },
                                      std::pair{ "f16::out.v_north_m_s", "gnc::init_v_north_m_s" },
                                      std::pair{ "f16::out.v_east_m_s", "gnc::init_v_east_m_s" },
                                      std::pair{ "f16::out.v_down_m_s", "gnc::init_v_down_m_s" },
                                      std::pair{ "f16::out.yaw_rad", "gnc::init_yaw_rad" },
                                      std::pair{ "f16::out.pitch_rad", "gnc::init_pitch_rad" },
                                      std::pair{ "f16::out.roll_rad", "gnc::init_roll_rad" } })
      {
        ss.make_connection<double>(from, to);
      }
    }

    // Geodetic position needs no modifier: Aetherion >= 0.13.0 publishes
    // out.lat_deg/out.lon_deg in the degrees the GPS FMU's inputs are named
    // for. Both ends carry the unit in the port name, which is the only reason
    // a bare connection here can be read as correct rather than merely
    // plausible -- and an Aetherion older than that fails at ss.load() naming
    // the port it cannot find, rather than silently feeding radians.
    ss.make_connection<double>("f16::out.lat_deg", "gps::latitude_deg");
    ss.make_connection<double>("f16::out.lon_deg", "gps::longitude_deg");
    ss.make_connection<double>("f16::out.alt_m", "gps::altitude_m");
    ss.make_connection<double>("f16::out.v_north_m_s", "gps::v_north_mps");
    ss.make_connection<double>("f16::out.v_east_m_s", "gps::v_east_mps");
    ss.make_connection<double>("f16::out.v_down_m_s", "gps::v_down_mps");

    // Body angular rates feed the IMU's gyroscope triad 1:1, and since
    // Aetherion 0.14.0 so does specific force. out.specificForce_* is
    // (F_aero + F_thrust)/m at the CG in body axes, with gravitation
    // structurally excluded -- exactly what the IMU FMU's inputs are named
    // for. Before that this example summed thrust and aero itself and divided
    // by mass in the stepping loop, which meant asserting host-side that
    // thrust acts along body +X. The plant knows its own installation
    // geometry; the bench does not, and no longer has to guess.
    ss.make_connection<double>("f16::out.p_rad_s", "imu::p_rad_s");
    ss.make_connection<double>("f16::out.q_rad_s", "imu::q_rad_s");
    ss.make_connection<double>("f16::out.r_rad_s", "imu::r_rad_s");
    ss.make_connection<double>("f16::out.specificForce_x_m_s2", "imu::f_x_mps2");
    ss.make_connection<double>("f16::out.specificForce_y_m_s2", "imu::f_y_mps2");
    ss.make_connection<double>("f16::out.specificForce_z_m_s2", "imu::f_z_mps2");

    // The BMP390's whole truth interface is altitude: its measurement model
    // owns the atmosphere (ISA) and the part's error model, and everything
    // else about its behaviour -- rate included -- is register state the
    // flight computer programs over I2C.
    ss.make_connection<double>("f16::out.alt_m", "baro::h_m");
    // And the air it is actually in. The part inverts the ISA from h_m when
    // nothing writes p_Pa, which is only right on a standard day; the plant
    // integrates its own atmosphere and publishes it, so on a non-standard
    // day (Aetherion's atm.deltaT_K / atm.deltaP_sl_Pa) the barometer reads
    // the day the aircraft is flying through rather than the book's.
    ss.make_connection<double>("f16::out.P_Pa", "baro::p_Pa");
    const std::function<double(const double&)> kelvin2celsius = [](const double& kelvin) { return kelvin - 273.15; };
    ss.make_connection<double>("f16::out.T_K", "baro::T_degC", kelvin2celsius);

    // The magnetometer's die temperature: ambient air, near enough for a part
    // whose temperature channel quantizes at 0.8 C. The field itself has no
    // plant output to connect -- it is computed in the stepping loop below,
    // because it depends on position *and* attitude and an Ecos connection
    // modifier sees only its single source variable.
    ss.make_connection<double>("f16::out.T_K", "mag::temperature_c", kelvin2celsius);

    // The check-case's trim condition: Kitty Hawk, NC, heading 45 deg, a
    // -0.172 deg residual bank, and the case's altitude and airspeed (see
    // kTrimCases). These are the conditions the published reference
    // trajectories (Aetherion's data/Atmos_11_TrimCheckSubsonicF16/ and
    // data/Atmos_12_TrimCheckSupersonicF16/) are tabulated from, so departing
    // from them means the run can no longer be checked against anything.
    //
    // There is no pitch parameter: pitch at trim *is* the angle of attack the
    // FMU's own trim solver finds, and forcing it from outside would either
    // duplicate that solve or contradict it. The published initial pitch
    // (2.643 deg for case 11, -0.737 deg nose-down for case 12) is therefore
    // an output to check, not an input to set -- which makes it one of the
    // more informative numbers in the whole run.
    //
    // solver.max_step_s is left at its default (0 = one implicit Radau step
    // per communication step); the integrator is L-stable, and capping
    // sub-steps costs wall time for no visible change at these dynamics.
    ecos::parameter_set trim_point;
    trim_point["f16::lat0_deg"] = options.lat0_deg;
    trim_point["f16::lon0_deg"] = options.lon0_deg;
    trim_point["f16::alt0_ft"] = options.alt0_ft;
    trim_point["f16::vt0_fps"] = options.vt0_fps;
    trim_point["f16::heading0_deg"] = options.heading0_deg;
    trim_point["f16::roll0_deg"] = options.roll0_deg;
    // Not trim geometry, but sim->init() applies exactly one named parameter
    // set, so the sensor configuration rides along here.
    trim_point["imu::sample_rate_hz"] = options.imu_rate_hz;
    // The part's sensitivity, from the one table both processes read.
    const hemerion::sensors::imu::ImuScale imu_scale = hemerion::sensors::imu::imu_scale_for(options.imu_range);
    trim_point["imu::accel_lsb_per_g"] = imu_scale.accel_lsb_per_g;
    trim_point["imu::gyro_lsb_per_dps"] = imu_scale.gyro_lsb_per_dps;
    // Written explicitly even though these match the GPS FMU's own defaults:
    // whether the receiver keeps a fix through this flight is the scenario's
    // most consequential setting, and it should be readable here rather than
    // inherited silently from modelDescription.xml. On case 11 the answer is
    // "yes, throughout" -- which is exactly why that run can serve as the
    // reference the other sensors are judged against. On case 12 it is
    // "never": same three settings, so the difference is the flight, not the
    // configuration.
    trim_point["gps::dynamic_platform"] = options.dynamic_platform;
    trim_point["gps::cocom_limits_enabled"] = options.cocom_limits;
    trim_point["gps::reacquisition_time_s"] = options.reacquisition_time_s;
    // The receiver's error model, in full: see GpsErrorModel.
    const GpsErrorModel& receiver = options.gps_correlated_errors ? kCorrelatedReceiver : kWhiteReceiver;
    // One stream per sensor, all derived from --seed; --gps-seed still wins for the receiver.
    trim_point["gps::seed"] = (options.gps_seed != 0) ? options.gps_seed : derived_seed(options.seed, 0);
    trim_point["imu::seed"] = derived_seed(options.seed, 1);
    trim_point["baro::seed"] = derived_seed(options.seed, 2);
    trim_point["mag::seed"] = derived_seed(options.seed, 3);
    // Each part's own oscillator, same magnitude and a different draw per part
    // (each FMU seeds its clock from its own seed). The magnetometer is absent
    // because the MMC5983MA has no time register to skew, and so is the
    // receiver: nothing downstream reads a GPS time of its own either. Both
    // show their clock error in when data arrives -- see host_time_s in the
    // flight computer's logs.
    trim_point["imu::clock_skew_sigma_ppm"] = options.sensor_clock_skew_ppm;
    trim_point["imu::clock_jitter_sigma_s"] = options.sensor_clock_jitter_s;
    trim_point["baro::clock_skew_sigma_ppm"] = options.sensor_clock_skew_ppm;
    trim_point["baro::clock_jitter_sigma_s"] = options.sensor_clock_jitter_s;
    // Simulation time starts once the flight computer has brought every bus
    // part up, so its bring-up commands take effect at t = 0 and the parts'
    // sample streams depend on the seed alone (part_bring_up.h).
    trim_point["imu::bring_up_timeout_s"] = options.bring_up_timeout_s;
    trim_point["baro::bring_up_timeout_s"] = options.bring_up_timeout_s;
    // The GNC FMU does not drive the magnetometer (it is not in the filter yet), so nothing would bring it up.
    trim_point["mag::bring_up_timeout_s"] = options.gnc ? 0.0 : options.bring_up_timeout_s;
    if (options.gnc)
    {
      // The frame origin the sidecar records (write_run_config), at the same full precision.
      trim_point["gnc::lat0_deg"] = options.lat0_deg;
      trim_point["gnc::lon0_deg"] = options.lon0_deg;
      trim_point["gnc::alt0_m"] = options.alt0_ft * kFeetToMetres;
      trim_point["gnc::fix_period_s"] = options.gps_period_s;
      trim_point["gnc::imu_range_dps"] = imu_range_dps(options.imu_range);
    }
    trim_point["gps::horizontal_pos_noise_m"] = receiver.horizontal_pos_noise_m;
    trim_point["gps::vertical_pos_noise_m"] = receiver.vertical_pos_noise_m;
    trim_point["gps::speed_noise_mps"] = receiver.speed_noise_mps;
    trim_point["gps::course_noise_deg"] = receiver.course_noise_deg;
    trim_point["gps::horizontal_pos_correlated_m"] = receiver.horizontal_pos_correlated_m;
    trim_point["gps::vertical_pos_correlated_m"] = receiver.vertical_pos_correlated_m;
    trim_point["gps::position_correlation_time_s"] = receiver.position_correlation_time_s;
    trim_point["gps::speed_correlated_mps"] = receiver.speed_correlated_mps;
    trim_point["gps::course_correlated_deg"] = receiver.course_correlated_deg;
    trim_point["gps::velocity_correlation_time_s"] = receiver.velocity_correlation_time_s;
    trim_point["gps::latency_s"] = options.gps_latency_s;
    trim_point["gps::accuracy_scale"] = receiver.accuracy_scale;
    trim_point["gps::vertical_speed_noise_mps"] = receiver.vertical_speed_noise_mps;
    trim_point["gps::vertical_speed_correlated_mps"] = receiver.vertical_speed_correlated_mps;
    trim_point["gps::velocity_error_model"] = static_cast<int>(options.gps_velocity_model);
    trim_point["gps::doppler_north_noise_mps"] = receiver.doppler_north_noise_mps;
    trim_point["gps::doppler_east_noise_mps"] = receiver.doppler_east_noise_mps;
    trim_point["gps::doppler_down_noise_mps"] = receiver.doppler_down_noise_mps;

    // The plant's environment. Written unconditionally, because every one of
    // these defaults to the calm standard day: a run that asks for nothing gets
    // the plant the published figures were measured on, and the .config sidecar
    // records what was asked for either way.
    trim_point["f16::wind.north_mps"] = options.wind_north_mps;
    trim_point["f16::wind.east_mps"] = options.wind_east_mps;
    trim_point["f16::wind.down_mps"] = options.wind_down_mps;
    trim_point["f16::atm.deltaT_K"] = options.atmosphere_delta_t_k;
    trim_point["f16::atm.deltaP_sl_Pa"] = options.atmosphere_delta_p_pa;
    if (options.turbulence_w20_mps > 0.0)
    {
      const DrydenAtAltitude dryden = dryden_low_altitude(options.alt0_ft * kFeetToMetres, options.turbulence_w20_mps);
      trim_point["f16::turb.sigma_u_mps"] = dryden.sigma_u_mps;
      trim_point["f16::turb.sigma_v_mps"] = dryden.sigma_v_mps;
      trim_point["f16::turb.sigma_w_mps"] = dryden.sigma_w_mps;
      trim_point["f16::turb.L_u_m"] = dryden.L_u_m;
      trim_point["f16::turb.L_v_m"] = dryden.L_v_m;
      trim_point["f16::turb.L_w_m"] = dryden.L_w_m;
      trim_point["f16::turb.seed"] = options.turbulence_seed;
    }
    ss.add_parameter_set("trimPoint", trim_point);

    // Ecos steps the models in parallel by default. With the GNC FMU it must step them in the order they were
    // added, so the bus master reads each part after the part has produced that step's samples: the run is then
    // a function of the seed alone.
    const auto sim = ss.load(std::make_unique<ecos::fixed_step_algorithm>(options.step_s, !options.gnc));

    sim->init("trimPoint");

    // Logged by TruthLogger rather than Ecos' csv_writer, which rounds every
    // real -- geodetic angles included -- to six decimal places. See the class
    // comment for what that costs in degrees, and what it used to cost when
    // these two ports were radians.
    TruthLogger truth_log(options.csv_path,
                          *sim,
                          with_drawn_errors({ "f16::out.alt_m",
                                              "f16::out.lat_deg",
                                              "f16::out.lon_deg",
                                              "f16::out.v_north_m_s",
                                              "f16::out.v_east_m_s",
                                              "f16::out.v_down_m_s",
                                              // Attitude is check-case content in its own right here, not
                                              // just an input to the magnetic-field computation: on an
                                              // open-loop trim flyout the Euler angles are where the drift
                                              // shows up first, and the published data tabulates all three.
                                              "f16::out.yaw_rad",
                                              "f16::out.pitch_rad",
                                              "f16::out.roll_rad",
                                              "f16::out.p_rad_s",
                                              "f16::out.q_rad_s",
                                              "f16::out.r_rad_s",
                                              "f16::out.vt_m_s",
                                              "f16::out.alpha_deg",
                                              "f16::out.beta_deg",
                                              "f16::out.mach",
                                              "f16::out.qbar_Pa",
                                              // The air the forces actually used: on a non-standard day
                                              // (atm.deltaT_K / atm.deltaP_sl_Pa) this is not ISA(alt), and it is
                                              // what the barometer is driven with.
                                              "f16::out.P_Pa",
                                              "f16::out.T_K",
                                              "f16::out.thrust_N",
                                              "f16::out.mass_kg",
                                              // What the IMU FMU actually receives: the plant's body-frame
                                              // specific force, one step behind plant truth like every
                                              // other connection.
                                              "imu::f_x_mps2",
                                              "imu::f_y_mps2",
                                              "imu::f_z_mps2",
                                              // Likewise for the magnetometer: the body-frame truth field
                                              // the host computed and wrote, so a decoded sample can be
                                              // compared against what the part was actually given.
                                              "mag::b_x_ut",
                                              "mag::b_y_ut",
                                              "mag::b_z_ut" }),
                          {});
    write_run_config(options.csv_path, options);
    append_initial_state(options.csv_path, *sim);

    auto* altitude = sim->get_real_property("f16::out.alt_m");
    auto* mach = sim->get_real_property("f16::out.mach");
    auto* airspeed = sim->get_real_property("f16::out.vt_m_s");

    // Magnetic-field plumbing: the field a magnetometer sees depends on where
    // the vehicle is *and* how it is pointing -- four plant outputs -- and an
    // Ecos connection modifier sees only its single source variable. So the
    // host computes the field after every step and writes the magnetometer's
    // inputs directly, giving the same one-communication-step transport delay
    // a connection would. WorldMagneticModel owns the model: WMM2025 to degree
    // and order 12, from NOAA's own coefficients, evaluated at --mag-date. The
    // declination it produces is written into the .config sidecar so the
    // analysis reads what this evaluated rather than carrying a second copy of
    // the model -- which is how the two quietly stop agreeing.
    auto* latitude = sim->get_real_property("f16::out.lat_deg");
    auto* longitude = sim->get_real_property("f16::out.lon_deg");
    auto* yaw = sim->get_real_property("f16::out.yaw_rad");
    auto* pitch = sim->get_real_property("f16::out.pitch_rad");
    auto* roll = sim->get_real_property("f16::out.roll_rad");
    auto* mag_bx = sim->get_real_property("mag::b_x_ut");
    auto* mag_by = sim->get_real_property("mag::b_y_ut");
    auto* mag_bz = sim->get_real_property("mag::b_z_ut");

    // What the run is judged on. On a trim flyout nothing "happens", so the
    // summary reports how far the aircraft departed from the condition it was
    // trimmed at -- which is the whole content of the check-case.
    const double alt0_m = altitude->get_value();
    double max_alt_excursion_m = 0.0;
    double max_speed_excursion_mps = 0.0;
    const double vt0_mps = airspeed->get_value();
    const auto wall_start = std::chrono::steady_clock::now();
    hemerion::examples::PacingMonitor pacing(options.realtime_factor, wall_start);

    std::cout << "[cosim] f16:    " << options.f16_fmu.string() << "\n"
              << "[cosim] gps:    " << options.gps_fmu.string() << "\n"
              << "[cosim] imu:    " << options.imu_fmu.string() << "\n"
              << "[cosim] baro:   " << options.baro_fmu.string() << "\n"
              << "[cosim] mag:    " << options.mag_fmu.string() << "\n"
              << "[cosim] step " << options.step_s << " s (" << 1.0 / options.gps_period_s << " Hz GPS, "
              << options.imu_rate_hz
              << " Hz IMU; BMP390 and MMC5983MA at the rates the flight computer programs), stop " << options.stop_s
              << " s\n"
              << "[cosim] check-case " << options.check_case << ": "
              << std::ranges::find(kTrimCases, std::string_view(options.check_case), &TrimCase::id)->summary
              << "\n"
              // Six decimals, as published: the stream default of six *significant* digits prints 36.019167 as
              // 36.0192, which is exactly the rounded FMU default the Options comment explains this example avoids.
              << "[cosim] plant: trimmed at " << std::fixed << std::setprecision(6) << options.lat0_deg << " deg N / "
              << options.lon0_deg << " deg E, " << std::defaultfloat << options.alt0_ft << " ft, " << options.vt0_fps
              << " ft/s, heading " << options.heading0_deg << " deg\n"
              << "[cosim] receiver: ";
    // Name the platform model only when there is one. Reporting "dynModel -1"
    // on the default run announces a mechanism that is not running, which
    // reads as a limit the reader then tries to attribute the dropout to.
    if (options.dynamic_platform >= 0)
    {
      std::cout << "dynModel " << options.dynamic_platform << ", ";
    }
    std::cout << "COCOM limits " << (options.cocom_limits ? "in force (18000 m AND 515 m/s)" : "disabled")
              << ", re-acquisition " << options.reacquisition_time_s << " s\n";

    std::cout << "[cosim] GPS errors: "
              << (options.gps_correlated_errors ? "time-correlated (Gauss-Markov) + white, hAcc/vAcc at 70 %" :
                                                  "white per epoch, hAcc/vAcc honest")
              << "; velocity "
              << (options.gps_velocity_model == GpsVelocityModel::kDoppler ? "per-axis Doppler" : "speed/course")
              << (options.gps_seed != 0 ? " (seed " + std::to_string(options.gps_seed) + ")" : "") << "\n";

    long print_counter = 0;
    const long print_period = std::lround(10.0 / options.step_s);  // one status line per 10 s of sim time
    // Carried across steps so a refusal holds the last good field rather than
    // zeroing the part's input; see the write below.
    WmmFieldBody last_field_body;
    bool reported_field_gap = false;
    // Where the vehicle is and how it is pointing, turned into the body-frame
    // field the part is immersed in. Written after each step, so it carries the
    // same one-communication-step transport delay every Ecos connection does --
    // and once before the first, so the magnetometer's bring-up measurements,
    // which it answers at t = 0 (--bring-up-timeout), see the field it sits in
    // rather than zero.
    const auto write_mag_field = [&] {
      WmmField field_ned;
      if (WorldMagneticModel::field_ned(
              latitude->get_value(), longitude->get_value(), altitude->get_value(), options.mag_date_year, field_ned) ==
          WmmError::kNone)
      {
        last_field_body = to_body(field_ned, yaw->get_value(), pitch->get_value(), roll->get_value());
      }
      else if (!reported_field_gap)
      {
        // Only reachable at a geographic pole, which none of these trajectories
        // visits. Holding the last good field beats writing a zero one into the
        // part as though it had measured that.
        std::cerr << "[cosim] warning: the field model refused this position; holding the last value\n";
        reported_field_gap = true;
      }
      const auto field_body_ut = last_field_body.to_microtesla();
      mag_bx->set_value(field_body_ut[0]);
      mag_by->set_value(field_body_ut[1]);
      mag_bz->set_value(field_body_ut[2]);
    };
    write_mag_field();
    truth_log.write_row(sim->iterations(), sim->time());  // the state at t = 0, before any stepping
    // The GNC FMU's estimate, logged in nav_estimate.csv's own format so compare_navigation.py reads either path.
    std::optional<NavLogger> nav_log;
    if (options.gnc)
    {
      nav_log.emplace(options.nav_csv_path, *sim);
    }

    while (sim->time() < options.stop_s)
    {
      sim->step();
      if (sim->iterations() == 1)
      {
        // The first step held (wall clock, not simulation time) until the
        // flight computer had brought the bus parts up; pace from its end.
        pacing.restart(sim->time());
      }

      write_mag_field();
      // After the specific-force write, so the logged imu:: inputs are the ones
      // the FMU will sample on the next step -- matching what csv_writer
      // recorded as a post-step listener.
      truth_log.write_row(sim->iterations(), sim->time());
      if (nav_log)
      {
        nav_log->write_row();
      }

      const double altitude_m = altitude->get_value();
      max_alt_excursion_m = std::max(max_alt_excursion_m, std::abs(altitude_m - alt0_m));
      max_speed_excursion_mps = std::max(max_speed_excursion_mps, std::abs(airspeed->get_value() - vt0_mps));
      if (++print_counter % print_period == 0)
      {
        std::cout << "[cosim] t=" << sim->time() << " s  alt=" << altitude_m << " m  vt=" << airspeed->get_value()
                  << " m/s  mach=" << mach->get_value() << "  hdg=" << yaw->get_value() * 180.0 / std::numbers::pi
                  << " deg\n";
      }
      // Sleeps to the same absolute target as always; also notes how late the step already was.
      pacing.pace(sim->time());
    }

    // The BMP390 FMU's rating diagnostic, read while the instance is still
    // live. The part converts outside its rated envelope without complaint
    // -- these counters are how the bench knows it happened. Zero is a
    // result too: on case 11 it says the whole flight sat inside the
    // envelope, which is what makes that run the cross-sensor reference.
    const int baro_conversions = sim->get_int_property("baro::conversions")->get_value();
    const int baro_out_of_rating = sim->get_int_property("baro::conversions_out_of_rating")->get_value();

    if (options.gnc)
    {
      print_gnc_summary(*sim, options.nav_csv_path);
    }

    const hemerion::examples::BringUpReport bring_up{
      options.bring_up_timeout_s,
      sim->get_int_property("imu::ready_at_start")->get_value(),
      sim->get_int_property("baro::ready_at_start")->get_value(),
      sim->get_int_property("mag::ready_at_start")->get_value(),
      !options.gnc,  // the gnc.fmu does not bring the magnetometer up
    };

    sim->terminate();

    // Whether --rtf held, and by how much it did not: the console and the sidecar, so a run whose
    // arrival stamps are not a clock says so where its logs are read.
    hemerion::examples::print_pacing(std::cout, pacing.report());
    hemerion::examples::append_pacing_to_sidecar(options.csv_path, pacing.report());
    hemerion::examples::print_bring_up(std::cout, bring_up);
    hemerion::examples::append_bring_up_to_sidecar(options.csv_path, bring_up);

    const long imu_frames_per_step = std::lround(options.step_s * options.imu_rate_hz);
    // One NAV-PVT frame per step regardless of fix validity -- a receiver
    // outside its envelope keeps talking, it just stops claiming a solution.
    // On case 11 it never stops claiming one; on case 12 it never starts.
    // Either way the frame count is the step count, which is the point.
    std::cout << "[cosim] done: " << sim->iterations() << " steps, "
              << std::lround(static_cast<double>(sim->iterations()) * options.step_s / options.gps_period_s)
              << " UBX-NAV-PVT frames emitted, " << sim->iterations() * std::max(1L, imu_frames_per_step)
              << " IMU samples buffered for the SPI controller\n"
              << "[cosim] the BMP390 and the MMC5983MA each answered at whatever rate the flight computer programmed "
                 "them to\n"
              << "[cosim] the BMP390 latched " << baro_conversions << " conversions, " << baro_out_of_rating
              << " outside its rated envelope (300-1250 hPa, -40..+85 degC)\n"
              // A trim flyout has no events, so what is worth reporting is how
              // far it drifted from the condition it was trimmed at. The
              // published solutions do drift, by tens of metres and fractions
              // of a degree over the window; a run that holds altitude to the
              // centimetre has not reproduced the check-case, it has replaced
              // it with a different problem.
              << "[cosim] trim drift: altitude " << max_alt_excursion_m
              << " m max excursion, true airspeed "
              // Final minus initial, so the sign reads as the turn: an aircraft that drifts from 45 to 45.47 deg
              // reports +0.47. The first version subtracted the other way round and printed that as -0.47.
              << max_speed_excursion_mps << " m/s, heading change " << std::showpos
              << yaw->get_value() * 180.0 / std::numbers::pi - options.heading0_deg << std::noshowpos
              << " deg at cut-off\n"
              << "[cosim] plant truth written to " << options.csv_path.string() << "\n";
  }
  catch (const std::exception& ex)
  {
    std::cerr << "error: " << ex.what() << "\n";
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
