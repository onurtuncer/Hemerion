// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file cosim_host_main.cpp
/// @brief Ecos co-simulation host closing the loop between Aetherion's
/// F16Plant.fmu and F16Autopilot.fmu, with all four of Hemerion's
/// hardware-simulator FMUs riding the same truth.
///
/// The scenarios are NASA TM-2015-218675's four **closed-loop autopilot
/// check-cases**, selected with --case. All four start from check-case 11's
/// trim condition (Kitty Hawk, 10 013 ft, 335 KTAS, heading 45 deg) and step
/// exactly one command:
///
///   13.1  altitude   +100 ft (10 013 -> 10 113 ft)      at t =  5 s
///   13.2  airspeed   KEAS -> 277 kt (from trim ~288)    at t =  5 s
///   13.3  course     45 -> 60 deg                       at t = 15 s
///   13.4  side-step  2000 ft right of the courseline    at t = 20 s
///
/// Topology: examples/f16_trim_ecos's open-loop wiring, plus the loop --
///
///   F16Plant.fmu  ── out.* (11 signals) ──>  F16Autopilot.fmu
///        ^                                        │
///        └────────── ctrl.* (4 surfaces) ─────────┘
///                                    cmd.* <── this host (the schedule)
///
/// and the four sensor FMUs consume plant truth exactly as in the trim
/// example, feeding the same f16_flight_computer executable -- this example
/// deliberately has no flight computer of its own.
///
/// **Why the communication step has to be short.** Aetherion's standalone 13.x examples evaluate their DML LQR as a
/// zero-order-hold discrete controller at the integration step rate --
/// feedback read from the *current* state, surfaces applied over that same
/// step, no transport delay -- at a recommended 0.02 s (their headers warn
/// that dt = 0.1 diverges: the LQR plant is stiff). Ecos cannot reproduce
/// zero delay: it is a Jacobi master -- every instance steps, *then*
/// connections transfer -- so the plant flies [t, t+h] on surfaces computed
/// from its state at t-h, one communication step late, and no stepping order
/// changes that. What the host can choose is h. The loop tolerates 11 ms
/// from state to surface, half a step of hold included (measured): 0.004 s
/// takes 6 ms, while 0.01 s takes 15 ms and has the ailerons oscillating from
/// stop to stop. The control
/// law itself is stateless (DAVEMLControlModel::evaluate() is const -- pure
/// LQR gains, no integrators), so cadence and delay are the *only*
/// differences between the two drivers of the same DML.
///
/// **The sensors do not all follow the loop down to 0.004 s.** Ecos'
/// fixed_step_algorithm takes a per-instance step-size hint and steps that
/// instance every Nth base step with dt = N x base. The GPS FMU emits one
/// NAV-PVT per do_step whatever dt is, so a 0.1 s hint keeps the 10 Hz
/// navigation rate of the trim example. The IMU at 250 Hz emits exactly one
/// frame per base step, and the
/// BMP390 and MMC5983MA convert at whatever ODR the flight computer programs
/// into their registers regardless of stepping -- base rate for all three.
///
/// **cmd.latOffset_ft is feedback, not a setpoint.** The standalone computes
/// the aircraft's lateral deviation from the original courseline every step
/// (flat earth about the initial position, R = 6 371 000 m) and feeds the
/// controller `deviation - commanded_step`. This host does the same, writing
/// the input after every step exactly like the magnetometer field -- the one
/// signal in the loop the plant cannot publish because it depends on where
/// the flight *began*. Cases 13.1-13.3 write a constant 0.
///
/// **Start-up.** The plant's ctrl.* inputs start at 0 and it does not
/// publish its trim deflections, while Ecos' init rounds hand the plant
/// whatever the autopilot computed during its own initialisation. The
/// trimPoint parameter set therefore seeds the autopilot's fb.*/cmd.* inputs
/// with the trim condition, so that its init-time output is the LQR's own
/// answer at trim -- approximately the trim deflections, the same property
/// the standalone relies on when it engages the controller at t = 0. The
/// initial KEAS command is then refined after init() from the plant's actual
/// density and airspeed, the way the standalone computes it.
///
/// Everything else -- FMU preflight, the truth logger, run-config sidecar,
/// the geomagnetic field -- matches examples/f16_trim_ecos, with the
/// shared pieces living in examples/common/ and modules/sensors.

#include "ecos/algorithm/fixed_step_algorithm.hpp"
#include "ecos/logger/logger.hpp"
#include "ecos/structure/simulation_structure.hpp"

// Deliberately one of Ecos' *internal* headers (its src/ tree, put on this
// target's include path by CMakeLists.txt) -- same preflight, same reasoning
// as examples/f16_trim_ecos/cosim_host_main.cpp.
#include "util/unzipper.hpp"

// The field model. A centred dipole lived in examples/common/ until
// 2026-09-28, duplicated between two examples with this file reaching across
// an include path into a third; it is now WMM2025 in modules/sensors, which
// is also where a filter carrying a declination correction would find it.
#include "Hemerion/mag/world_magnetic_model.h"

#include "Hemerion/imu/imu_types.h"

#include "environment.hpp"
#include "gnc_fmu_host.hpp"
#include "nav_feedback.hpp"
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
#include <memory>
#include <optional>
#include <numbers>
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

// Compile-time defaults injected by CMakeLists.txt; every one can be
// overridden on the command line, so an empty default (FMU not found at
// configure time) is not fatal until the run actually needs it.
#ifndef HEMERION_F16_FMU_PATH
#define HEMERION_F16_FMU_PATH ""
#endif
#ifndef HEMERION_AP_FMU_PATH
#define HEMERION_AP_FMU_PATH ""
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

constexpr double kPi = std::numbers::pi;
constexpr double kFtPerM = 1.0 / 0.3048;
// The standalone's own conversion constants (F16AltitudeChangeSimulator):
// matching them exactly is what makes a KEAS printed here comparable to one
// printed there.
constexpr double kKtMps = 0.5144444;
constexpr double kRhoSlKgM3 = 1.225;
// The standalone's flat-earth radius for the lateral-deviation feedback.
constexpr double kLatDevEarthRadiusM = 6'371'000.0;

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
  std::filesystem::path ap_fmu = HEMERION_AP_FMU_PATH;
  std::filesystem::path gps_fmu = HEMERION_GPS_FMU_PATH;
  std::filesystem::path imu_fmu = HEMERION_IMU_FMU_PATH;
  std::filesystem::path baro_fmu = HEMERION_BMP390_FMU_PATH;
  std::filesystem::path mag_fmu = HEMERION_MMC5983MA_FMU_PATH;
  std::filesystem::path csv_path = "results/f16_truth.csv";
  // --gnc: the flight computer as an FMU (modules/gnc/fmu, examples/common/gnc_fmu_host.hpp), the bus master in
  // place of a separate f16_flight_computer, as in f16_trim_cosim. Its estimate goes to nav_csv_path.
  bool gnc = false;
  std::filesystem::path gnc_fmu = HEMERION_GNC_FMU_PATH;
  std::filesystem::path nav_csv_path = "results/nav_estimate.csv";
  std::string check_case = "13.1";
  // Per-case default (the longest published reference window); --stop overrides.
  double stop_s = 60.0;
  // Check-case 11's trim condition, shared by all four autopilot cases. Six
  // decimals, as published -- see the trim example's Options for why the
  // FMU's own four-decimal defaults are not used.
  double lat0_deg = 36.019167;  // Kitty Hawk, NC
  double lon0_deg = -75.674444;
  double alt0_ft = 10013.0;
  double vt0_fps = 565.685;    // 335.15 KTAS
  double heading0_deg = 45.0;  // north-east; also the reference courseline for 13.4
  double roll0_deg = -0.172;
  // Base communication step: the closed loop's cadence (see the file header
  // for why it has to be short).
  double step_s = 0.004;
  double gps_period_s = 0.1;     // GPS step-size hint == NAV-PVT period (10 Hz)
  double imu_rate_hz = 250.0;    // IMU output data rate
  double realtime_factor = 0.0;  // 0 = run as fast as possible
  // How long the bus parts' FMUs hold the first step for the flight computer to
  // bring them up (their bring_up_timeout_s). 0 = do not hold.
  double bring_up_timeout_s = 30.0;
  // Receiver dynamics envelope -- identical to the trim example, and far
  // inside every limit on all four cases (the maneuvers stay subsonic at
  // ~3 km).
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
  hemerion::examples::GpsOutageOption gps_outage;  ///< --gps-outage: a scripted loss of the fix
  /// Where the autopilot's fb.* comes from; anything but the plant needs --gnc.
  hemerion::examples::Feedback feedback = hemerion::examples::Feedback::kTruth;
  bool feedback_from_start = false;  ///< fly on the estimate before it is valid too
  double command_delay_s = 0.0;      ///< the check-case's manoeuvre this much later
  double feedback_blend_s = 1.0;     ///< time constant of the blending in nav_feedback.hpp; 0: the raw estimate
  int gnc_replay = 0;                ///< --gnc: IMU intervals of a late fix re-run per IMU sample; 0 = at once
  double gnc_mag_sigma_ut = 0.0;     ///< --gnc: magnetometer noise given to the filter; 0 = not driven
  double mag_hard_iron_ut = -1.0;    ///< 1-sigma per axis of the drawn hard iron; negative = the FMU's default
  double mag_soft_iron = 0.0;        ///< 1-sigma of the drawn soft-iron matrix elements
  double mag_calibrate_deg = 0.0;    ///< --gnc-mag: largest tilt of the calibration before the flight; 0 = none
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

/// @brief The four closed-loop autopilot check-cases.
///
/// Every command schedule below is read out of Aetherion's standalone
/// sources (src/Examples/F16{Altitude,Airspeed,Heading,LateralSideStep}*
/// .cpp), which in turn implement the NASA scenario definitions. A NaN KEAS
/// command means "hold the trim KEAS", whose value only exists after the
/// plant has trimmed -- it is computed post-init from the plant's own
/// density and airspeed, the way the standalone computes it.
struct AutopilotCase
{
  std::string_view id;
  std::string_view summary;
  double stop_s;            ///< Longest published reference window [s].
  double alt_cmd_ft;        ///< Altitude command after alt_step_time_s [ft].
  double alt_step_time_s;   ///< 0 = commanded from the start.
  double keas_cmd_kt;       ///< KEAS command after keas_step_time_s; NaN = hold trim.
  double keas_step_time_s;  ///< 0 = commanded from the start.
  double chi_cmd_deg;       ///< Course command after chi_step_time_s [deg].
  double chi_step_time_s;   ///< 0 = commanded from the start.
  double lat_step_ft;       ///< Lateral side-step, +right of course; 0 = none.
  double lat_step_time_s;   ///< When the side-step is commanded [s].
};

constexpr double kHoldTrimKeas = std::numeric_limits<double>::quiet_NaN();

constexpr std::array<AutopilotCase, 4> kAutopilotCases = { {
    { "13.1",
      "subsonic altitude change, +100 ft at t = 5 s",
      60.0,  //
      10113.0,
      5.0,
      kHoldTrimKeas,
      0.0,
      45.0,
      0.0,
      0.0,
      0.0 },
    { "13.2",
      "subsonic airspeed change, KEAS -> 277 kt at t = 5 s",
      60.0,  //
      10013.0,
      0.0,
      277.0,
      5.0,
      45.0,
      0.0,
      0.0,
      0.0 },
    { "13.3",
      "subsonic heading change, course 45 -> 60 deg at t = 15 s",
      240.0,  //
      10013.0,
      0.0,
      kHoldTrimKeas,
      0.0,
      60.0,
      15.0,
      0.0,
      0.0 },
    { "13.4",
      "subsonic lateral side-step, 2000 ft right at t = 20 s",
      240.0,  //
      10013.0,
      0.0,
      kHoldTrimKeas,
      0.0,
      45.0,
      0.0,
      2000.0,
      20.0 },
} };

void print_usage()
{
  std::cout << "usage: f16_autopilot_cosim [--case 13.1|13.2|13.3|13.4] [--f16 <F16Plant.fmu>] [--ap "
               "<F16Autopilot.fmu>]\n"
               "                           [--gps <fmu>] [--imu <fmu>] [--baro <fmu>] [--mag <fmu>]\n"
               "                           [--imu-rate <hz>] [--gps-period <s>]\n"
               "                           [--dyn-model <code>] [--no-cocom] [--reacq <s>]\n"
               "                           [--gps-errors white|correlated] [--gps-seed <n>]\n"
               "                           [--gps-velocity doppler|speed-course]\n"
               "                           [--wind <n,e,d>] [--turbulence <w20>] [--atmosphere <dT,dP>]\n"
               "                           [--stop <s>] [--step <s>] [--csv <file>] [--rtf <x>]\n"
               "                           [--gnc [--gnc-fmu <file>] [--nav-csv <file>]]\n"
               "\n"
               "  --case      NASA TM-2015-218675 closed-loop check-case (default 13.1):\n"
               "                13.1 = +100 ft altitude step at t=5 s        (60 s window)\n"
               "                13.2 = KEAS step to 277 kt at t=5 s          (60 s window)\n"
               "                13.3 = course step 45 -> 60 deg at t=15 s    (240 s window)\n"
               "                13.4 = 2000 ft lateral side-step at t=20 s   (240 s window)\n"
               "              Sets the default stop time; an explicit --stop still wins\n"
               "  --f16       path to Aetherion's F16Plant.fmu (default: configure-time location)\n"
               "  --ap        path to Aetherion's F16Autopilot.fmu (default: configure-time location)\n"
               "  --gps/--imu/--baro/--mag  paths to the packaged Hemerion sensor FMUs\n"
               "  --imu-rate  IMU output data rate [Hz] (default 250 = one frame per base step)\n"
               "  --gps-period  NAV-PVT period [s] (default 0.1 = the 10 Hz of the trim example;\n"
               "              must be a whole number of base steps)\n"
               "  --dyn-model u-blox dynModel platform code (default 8 = airborne <4 g; every\n"
               "              case here stays far inside it)\n"
               "  --no-cocom  clear the COCOM export cut-off (default: in force, never approached)\n"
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
               "  --feedback  what the autopilot flies on: truth (default, the plant), nav (with --gnc: the\n"
               "              estimate and the gyro, with ideal air data) or nav-inertial (the same, with air\n"
               "              data from the estimated velocity, for still air only)\n"
               "  --feedback-from  with nav feedback: valid (default: the plant's true state until the filter has\n"
               "              declared its estimate valid, 30 s of GNSS, then the estimate) or start (the estimate\n"
               "              from t = 0)\n"
               "  --command-delay  start the check-case's manoeuvre this much later [s] (default 0), to fly it on\n"
               "              the estimate: all of them come before the estimate is valid\n"
               "  --feedback-blend  with nav feedback: time constant [s] with which the estimate's corrections\n"
               "              reach the autopilot (default 1; 0 = in one step, which saturates the ailerons)\n"
               "  --gnc-replay  with --gnc: re-run a late fix over several steps, at most this many IMU\n"
               "              intervals per sample, as on the target (default 0 = at once; 2 or more)\n"
               "  --gnc-mag   with --gnc: also drive the magnetometer and fuse it, with this noise per axis\n"
               "              [uT] given to the filter (0.5 is the FMU's own; default 0 = not used)\n"
               "  --mag-hard-iron  drawn hard iron, 1 sigma per axis [uT] (default: the FMU's, 1)\n"
               "  --mag-soft-iron  drawn soft iron, 1 sigma per matrix element (default 0)\n"
               "  --mag-calibrate  with --gnc-mag: calibrate the magnetometer before the flight, turning the\n"
               "              aircraft through all headings with up to this much pitch and roll [deg]\n"
               "              (default 0 = not calibrated)\n"
               "  --gps-outage  <start>,<end>: no GNSS fix for epochs valid in [start, end) s (default none). The\n"
               "              receiver keeps sending, without a fix; the filter flies on the IMU and the barometer\n"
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
               "  --stop      simulation stop time [s] (default: the case's reference window)\n"
               "  --step      base communication step [s] (default 0.004; this is the closed\n"
               "              loop's sample period AND its transport delay -- see the file header)\n"
               "  --csv       plant truth output CSV (default results/f16_truth.csv)\n"
               "  --rtf       real-time factor pacing, e.g. 1 = wall-clock speed; 0 = unpaced (default)\n"
               "  --gnc       load hemerion_gnc_fmu.fmu as the bus master instead of waiting for f16_flight_computer:\n"
               "              the same drivers and filter in lockstep, the estimate to --nav-csv (default\n"
               "              results/nav_estimate.csv); see --gnc-mag for the\n"
               "              magnetometer. Do not start the\n"
               "              flight computer as well.\n"
               "  --gnc-fmu   path to the packaged hemerion_gnc_fmu.fmu (default: build-tree artifact)\n";
}

struct ValueOption
{
  std::string_view name;
  void (*apply)(Options&, const char*);
};

constexpr std::array<ValueOption, 42> kValueOptions = { {
    // Only records the choice; the case's defaults were applied in parse_args()'s first pass.
    { "--case", [](Options& o, const char* v) { o.check_case = v; } },
    { "--f16", [](Options& o, const char* v) { o.f16_fmu = v; } },
    { "--ap", [](Options& o, const char* v) { o.ap_fmu = v; } },
    { "--gps", [](Options& o, const char* v) { o.gps_fmu = v; } },
    { "--imu", [](Options& o, const char* v) { o.imu_fmu = v; } },
    { "--baro", [](Options& o, const char* v) { o.baro_fmu = v; } },
    { "--mag", [](Options& o, const char* v) { o.mag_fmu = v; } },
    { "--imu-rate", [](Options& o, const char* v) { o.imu_rate_hz = std::stod(v); } },
    { "--gps-period", [](Options& o, const char* v) { o.gps_period_s = std::stod(v); } },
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
    { "--feedback", [](Options& o, const char* v) { o.feedback = hemerion::examples::feedback_from(v); } },
    { "--feedback-from",
      [](Options& o, const char* v) {
        const std::string_view from(v);
        if (from != "valid" && from != "start")
        {
          throw std::invalid_argument("--feedback-from must be valid or start");
        }
        o.feedback_from_start = from == "start";
      } },
    { "--command-delay",
      [](Options& o, const char* v) {
        o.command_delay_s = std::stod(v);
        if (!(o.command_delay_s >= 0.0))
        {
          throw std::invalid_argument("--command-delay must be 0 or more");
        }
      } },
    { "--feedback-blend",
      [](Options& o, const char* v) {
        o.feedback_blend_s = std::stod(v);
        if (!(o.feedback_blend_s >= 0.0))
        {
          throw std::invalid_argument("--feedback-blend must be 0 or more");
        }
      } },
    { "--gnc-replay",
      [](Options& o, const char* v) {
        o.gnc_replay = std::stoi(v);
        if (o.gnc_replay < 0 || o.gnc_replay == 1)
        {
          throw std::invalid_argument("--gnc-replay must be 0 (at once), or 2 and more: 1 never catches up");
        }
      } },
    { "--gnc-mag",
      [](Options& o, const char* v) {
        o.gnc_mag_sigma_ut = std::stod(v);
        if (!(o.gnc_mag_sigma_ut >= 0.0))
        {
          throw std::invalid_argument("--gnc-mag must be a noise in uT, or 0 (magnetometer not used)");
        }
      } },
    { "--mag-hard-iron", [](Options& o, const char* v) { o.mag_hard_iron_ut = std::stod(v); } },
    { "--mag-soft-iron", [](Options& o, const char* v) { o.mag_soft_iron = std::stod(v); } },
    { "--mag-calibrate",
      [](Options& o, const char* v) {
        o.mag_calibrate_deg = std::stod(v);
        if (!(o.mag_calibrate_deg >= 0.0 && o.mag_calibrate_deg <= 90.0))
        {
          throw std::invalid_argument("--mag-calibrate must be a tilt from 0 (no calibration) to 90 deg");
        }
      } },
    { "--gps-outage", [](Options& o, const char* v) { o.gps_outage = hemerion::examples::parse_gps_outage(v); } },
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
    { "--stop", [](Options& o, const char* v) { o.stop_s = std::stod(v); } },
    { "--step", [](Options& o, const char* v) { o.step_s = std::stod(v); } },
    { "--csv", [](Options& o, const char* v) { o.csv_path = v; } },
    { "--rtf", [](Options& o, const char* v) { o.realtime_factor = std::stod(v); } },
    { "--gnc-fmu", [](Options& o, const char* v) { o.gnc_fmu = v; } },
    { "--nav-csv", [](Options& o, const char* v) { o.nav_csv_path = v; } },
    { "--bring-up-timeout", [](Options& o, const char* v) { o.bring_up_timeout_s = std::stod(v); } },
    // Position only -- kept for the same reason the trim example has it (a
    // standalone comparison needs the standalone's five-decimal rounding).
    // Altitude, airspeed, heading and roll are deliberately NOT options:
    // all four cases *are* the case-11 trim, and letting those drift would
    // silently detach the run from every reference it can be checked against.
    { "--lat0", [](Options& o, const char* v) { o.lat0_deg = std::stod(v); } },
    { "--lon0", [](Options& o, const char* v) { o.lon0_deg = std::stod(v); } },
} };

const AutopilotCase* find_case(std::string_view id)
{
  const auto found = std::ranges::find(kAutopilotCases, id, &AutopilotCase::id);
  return found != kAutopilotCases.end() ? &*found : nullptr;
}

bool parse_args(int argc, char** argv, Options& options)
{
  // A check-case is a set of defaults, so it is applied before anything else
  // on the command line regardless of where --case appears (same reasoning
  // as the trim example: `--stop 30 --case 13.3` must keep the 30).
  for (int i = 1; i + 1 < argc; ++i)
  {
    if (std::string_view(argv[i]) != "--case")
    {
      continue;
    }
    const AutopilotCase* trim_case = find_case(argv[i + 1]);
    if (trim_case == nullptr)
    {
      std::cerr << "unknown check-case: " << argv[i + 1]
                << " (this example flies the closed-loop autopilot cases 13.1-13.4; "
                << "the open-loop trim flyouts 11 and 12 are examples/f16_trim_ecos)\n";
      return false;
    }
    options.check_case = trim_case->id;
    options.stop_s = trim_case->stop_s;
  }

  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h")
    {
      print_usage();
      return false;
    }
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
    const auto option = std::ranges::find(kValueOptions, std::string_view(arg), &ValueOption::name);
    if (option == kValueOptions.end())
    {
      std::cerr << "unknown option: " << arg << "\n";
      print_usage();
      return false;
    }
    if (i + 1 >= argc)
    {
      std::cerr << arg << " needs a value\n";
      return false;
    }
    try
    {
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
    catch (const std::exception&)
    {
      std::cerr << "invalid value for " << arg << ": " << argv[i] << "\n";
      return false;
    }
  }
  if (options.feedback != hemerion::examples::Feedback::kTruth && !options.gnc)
  {
    std::cerr << "--feedback nav and nav-inertial need --gnc\n";
    return false;
  }
  return true;
}

/// Same environmental preflight as the trim example: prove one .fmu can be
/// unpacked with Ecos' own unzip() before six loads depend on it, and name
/// the archiver and the fix when it cannot. See f16_trim_ecos for the two
/// Windows PATH/SHELL traps this catches.
[[nodiscard]] bool preflight_fmu_extraction(const std::filesystem::path& archive)
{
  std::error_code ec;
  const std::filesystem::path probe_dir =
      std::filesystem::temp_directory_path(ec) /
      ("hemerion_unzip_probe_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  if (ec || !std::filesystem::create_directories(probe_dir, ec) || ec)
  {
    return true;  // a temp-dir problem is Ecos' to report, not this probe's
  }
  const bool extracted = ecos::unzip(archive, probe_dir);
  std::filesystem::remove_all(probe_dir, ec);
  if (!extracted)
  {
    std::cerr << "error: cannot unpack " << archive.string() << "\n"
              << "       Ecos spawns 'tar' (or 'unzip' under a bash SHELL) for every .fmu; that call\n"
                 "       failed before the simulation started. See examples/f16_trim_ecos/README.md\n"
                 "       for the two Windows PATH/SHELL traps that produce this and their fixes.\n";
    return false;
  }
  return true;
}

/// Run-configuration sidecar, `<truth stem>.config` beside the CSV -- same
/// shape and same reasoning as the trim example: a figure that does not say
/// which case and which schedule produced it will be read as another one.
void write_run_config(const std::filesystem::path& csv_path,
                      const Options& options,
                      const AutopilotCase& ap_case,
                      double keas_trim_kt)
{
  std::filesystem::path config_path = csv_path;
  config_path.replace_extension(".config");
  std::ofstream out(config_path);
  if (!out)
  {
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
  out << "feedback=" << hemerion::examples::feedback_name(options.feedback) << "\n";
  out << "feedback_blend_s=" << options.feedback_blend_s << "\n";
  out << "feedback_from=" << (options.feedback_from_start ? "start" : "valid") << "\n";
  out << "command_delay_s=" << options.command_delay_s << "\n";
  if (options.gps_outage.set())
  {
    out << "gps_outage_start_s=" << options.gps_outage.start_s << "\n"
        << "gps_outage_end_s=" << options.gps_outage.end_s << "\n";
  }
  out << "check_case=" << options.check_case << "\n"
      << "alt_cmd_ft=" << ap_case.alt_cmd_ft << "\n"
      << "alt_step_time_s=" << ap_case.alt_step_time_s << "\n"
      << "keas_cmd_kt=" << (std::isnan(ap_case.keas_cmd_kt) ? keas_trim_kt : ap_case.keas_cmd_kt) << "\n"
      << "keas_step_time_s=" << ap_case.keas_step_time_s << "\n"
      << "keas_trim_kt=" << keas_trim_kt << "\n"
      << "chi_cmd_deg=" << ap_case.chi_cmd_deg << "\n"
      << "chi_step_time_s=" << ap_case.chi_step_time_s << "\n"
      << "lat_step_ft=" << ap_case.lat_step_ft << "\n"
      << "lat_step_time_s=" << ap_case.lat_step_time_s << "\n"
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
      // The frame origin at full precision, as f16_trim_cosim writes it: six significant digits put it on an 11 m
      // grid (36.0192 / -75.6744 is 5.4 m from the trim point), and the GNC FMU, Aetherion's replay and
      // compare_navigation.py must all build the same frame.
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

/// Truth log written by the host, not Ecos' csv_writer -- same class, same
/// full-precision reasoning as the trim example (geodetic angles must not
/// carry the logger's own rounding).
class TruthLogger
{
public:
  TruthLogger(const std::filesystem::path& path,
              const ecos::simulation& sim,
              const std::vector<std::string>& real_variables)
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
    out_ << std::setprecision(std::numeric_limits<double>::max_digits10);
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
    out_ << "\n";
  }

  void write_row(std::uint64_t iterations, double time_s)
  {
    out_ << iterations << ", " << time_s;
    for (const auto* property : reals_)
    {
      out_ << ", " << property->get_value();
    }
    out_ << "\n";
  }

private:
  std::ofstream out_;
  std::vector<ecos::property_t<double>*> reals_;
};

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
  const AutopilotCase& ap_case = *find_case(options.check_case);

  for (const auto& [label, path] : { std::pair{ "f16", options.f16_fmu },
                                     std::pair{ "ap", options.ap_fmu },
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

  if (!preflight_fmu_extraction(options.gps_fmu))
  {
    return EXIT_FAILURE;
  }

  ecos::log::set_logging_level(ecos::log::level::info);

  try
  {
    ecos::simulation_structure ss;
    // String-URI overload for the same cross-drive reason as the trim
    // example. The third argument is the fixed-step algorithm's per-instance
    // step-size hint: the instance steps every ceil(hint/base) base steps
    // with the scaled dt. The plant, the autopilot, the IMU and both I2C
    // parts run at base rate; the GPS is decimated to its NAV-PVT period
    // (see the file header for why).
    ss.add_model("f16", options.f16_fmu.string());
    ss.add_model("ap", options.ap_fmu.string());
    ss.add_model("gps", options.gps_fmu.string(), options.gps_period_s);
    ss.add_model("imu", options.imu_fmu.string());
    ss.add_model("baro", options.baro_fmu.string());
    ss.add_model("mag", options.mag_fmu.string());
    if (options.gnc)
    {
      // Last, and stepped last (see the algorithm below), with the plant's state on its init_* inputs.
      hemerion::examples::add_gnc_model(ss, options.gnc_fmu);
    }

    // ---- truth -> sensors: identical to the trim example ----
    ss.make_connection<double>("f16::out.lat_deg", "gps::latitude_deg");
    ss.make_connection<double>("f16::out.lon_deg", "gps::longitude_deg");
    ss.make_connection<double>("f16::out.alt_m", "gps::altitude_m");
    ss.make_connection<double>("f16::out.v_north_m_s", "gps::v_north_mps");
    ss.make_connection<double>("f16::out.v_east_m_s", "gps::v_east_mps");
    ss.make_connection<double>("f16::out.v_down_m_s", "gps::v_down_mps");
    ss.make_connection<double>("f16::out.p_rad_s", "imu::p_rad_s");
    ss.make_connection<double>("f16::out.q_rad_s", "imu::q_rad_s");
    ss.make_connection<double>("f16::out.r_rad_s", "imu::r_rad_s");
    ss.make_connection<double>("f16::out.specificForce_x_m_s2", "imu::f_x_mps2");
    ss.make_connection<double>("f16::out.specificForce_y_m_s2", "imu::f_y_mps2");
    ss.make_connection<double>("f16::out.specificForce_z_m_s2", "imu::f_z_mps2");
    ss.make_connection<double>("f16::out.alt_m", "baro::h_m");
    // And the air it is actually in. The part inverts the ISA from h_m when
    // nothing writes p_Pa, which is only right on a standard day; the plant
    // integrates its own atmosphere and publishes it, so on a non-standard
    // day (Aetherion's atm.deltaT_K / atm.deltaP_sl_Pa) the barometer reads
    // the day the aircraft is flying through rather than the book's.
    ss.make_connection<double>("f16::out.P_Pa", "baro::p_Pa");
    const std::function<double(const double&)> kelvin2celsius = [](const double& kelvin) { return kelvin - 273.15; };
    ss.make_connection<double>("f16::out.T_K", "baro::T_degC", kelvin2celsius);
    ss.make_connection<double>("f16::out.T_K", "mag::temperature_c", kelvin2celsius);

    // ---- the loop: plant state -> autopilot feedback, 1:1 by name ----
    // Or, with --feedback, the GNC FMU's estimate in its place: nav_feedback.hpp.
    hemerion::examples::connect_plant_feedback(ss, options.feedback, options.feedback_from_start);

    // ---- the loop closed: autopilot surfaces -> plant controls ----
    ss.make_connection<double>("ap::ctrl.el_deg", "f16::ctrl.el_deg");
    ss.make_connection<double>("ap::ctrl.ail_deg", "f16::ctrl.ail_deg");
    ss.make_connection<double>("ap::ctrl.rdr_deg", "f16::ctrl.rdr_deg");
    ss.make_connection<double>("ap::ctrl.pwr_pct", "f16::ctrl.pwr_pct");

    // The trim condition and sensor configuration, plus the start-up seeds
    // for the autopilot described in the file header. The seeds only have
    // to put the LQR near its trim operating point for the evaluation Ecos
    // runs during initialisation; from the first step onward every fb.*
    // value comes off the plant.
    ecos::parameter_set trim_point;
    trim_point["f16::lat0_deg"] = options.lat0_deg;
    trim_point["f16::lon0_deg"] = options.lon0_deg;
    trim_point["f16::alt0_ft"] = options.alt0_ft;
    trim_point["f16::vt0_fps"] = options.vt0_fps;
    trim_point["f16::heading0_deg"] = options.heading0_deg;
    trim_point["f16::roll0_deg"] = options.roll0_deg;
    trim_point["imu::sample_rate_hz"] = options.imu_rate_hz;
    // The part's sensitivity, from the one table both processes read.
    const hemerion::sensors::imu::ImuScale imu_scale = hemerion::sensors::imu::imu_scale_for(options.imu_range);
    trim_point["imu::accel_lsb_per_g"] = imu_scale.accel_lsb_per_g;
    trim_point["imu::gyro_lsb_per_dps"] = imu_scale.gyro_lsb_per_dps;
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
    // Without --gnc-mag the GNC FMU leaves the magnetometer alone, so nothing would bring it up.
    const bool mag_driven = !options.gnc || options.gnc_mag_sigma_ut > 0.0;
    trim_point["mag::bring_up_timeout_s"] = mag_driven ? options.bring_up_timeout_s : 0.0;
    if (options.mag_hard_iron_ut >= 0.0)
    {
      trim_point["mag::hard_iron_sigma_ut"] = options.mag_hard_iron_ut;
    }
    trim_point["mag::soft_iron_sigma"] = options.mag_soft_iron;
    if (options.gnc)
    {
      // The frame origin the sidecar records (write_run_config), at the same full precision.
      hemerion::examples::set_gnc_parameters(trim_point,
                                             options.lat0_deg,
                                             options.lon0_deg,
                                             options.alt0_ft * kFeetToMetres,
                                             options.gps_period_s,
                                             options.imu_range,
                                             options.gnc_replay);
      hemerion::examples::set_gnc_magnetometer(trim_point, options.gnc_mag_sigma_ut, options.mag_date_year);
      if (options.gnc_mag_sigma_ut > 0.0)
      {
        WmmField field;
        if (WorldMagneticModel::field_ned(
                options.lat0_deg, options.lon0_deg, options.alt0_ft * kFeetToMetres, options.mag_date_year, field) !=
            WmmError::kNone)
        {
          throw std::runtime_error("no magnetic field model at the initial position");
        }
        hemerion::examples::calibrate_gnc_magnetometer(trim_point,
                                                       options.mag_calibrate_deg,
                                                       options.mag_hard_iron_ut,
                                                       options.mag_soft_iron,
                                                       derived_seed(options.seed, 3),
                                                       field);
      }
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
    if (options.gps_outage.set())
    {
      trim_point["gps::outage_start_s"] = options.gps_outage.start_s;
      trim_point["gps::outage_end_s"] = options.gps_outage.end_s;
    }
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
    trim_point["ap::fb.alt_m"] = options.alt0_ft / kFtPerM;
    trim_point["ap::fb.vt_m_s"] = options.vt0_fps / kFtPerM;
    trim_point["ap::fb.rho_kg_m3"] = 0.9046;  // ISA at 3 052 m; a seed, not truth
    trim_point["ap::fb.alpha_deg"] = 2.656;   // Aetherion's trim alpha (case 11)
    trim_point["ap::fb.beta_deg"] = 0.0;
    trim_point["ap::fb.roll_rad"] = options.roll0_deg * kPi / 180.0;
    trim_point["ap::fb.pitch_rad"] = 2.656 * kPi / 180.0;  // pitch = alpha in level trim
    trim_point["ap::fb.yaw_rad"] = options.heading0_deg * kPi / 180.0;
    trim_point["ap::fb.p_rad_s"] = 0.0;
    trim_point["ap::fb.q_rad_s"] = 0.0;
    trim_point["ap::fb.r_rad_s"] = 0.0;
    trim_point["ap::cmd.altCmd_ft"] = options.alt0_ft;
    // The standalone's trim-KEAS value for this exact condition
    // (F16AltitudeChangeCmds); replaced after init() by the value computed
    // from the plant's own density and airspeed.
    trim_point["ap::cmd.keasCmd_kt"] = 287.8088596053291;
    trim_point["ap::cmd.baseChiCmd_deg"] = options.heading0_deg;
    trim_point["ap::cmd.latOffset_ft"] = 0.0;
    ss.add_parameter_set("trimPoint", trim_point);

    // In parallel by default; with the GNC FMU in the order the models were added, so the bus master reads each
    // part after the part has produced that step's samples and the run is a function of the seed alone.
    const auto sim = ss.load(std::make_unique<ecos::fixed_step_algorithm>(options.step_s, !options.gnc));
    sim->init("trimPoint");

    auto* altitude = sim->get_real_property("f16::out.alt_m");
    auto* airspeed = sim->get_real_property("f16::out.vt_m_s");
    auto* density = sim->get_real_property("f16::out.rho_kg_m3");
    auto* latitude = sim->get_real_property("f16::out.lat_deg");
    auto* longitude = sim->get_real_property("f16::out.lon_deg");
    auto* yaw = sim->get_real_property("f16::out.yaw_rad");
    auto* pitch = sim->get_real_property("f16::out.pitch_rad");
    auto* roll = sim->get_real_property("f16::out.roll_rad");
    auto* mag_bx = sim->get_real_property("mag::b_x_ut");
    auto* mag_by = sim->get_real_property("mag::b_y_ut");
    auto* mag_bz = sim->get_real_property("mag::b_z_ut");
    auto* cmd_alt = sim->get_real_property("ap::cmd.altCmd_ft");
    auto* cmd_keas = sim->get_real_property("ap::cmd.keasCmd_kt");
    auto* cmd_chi = sim->get_real_property("ap::cmd.baseChiCmd_deg");
    auto* cmd_lat = sim->get_real_property("ap::cmd.latOffset_ft");

    // The hold-KEAS command, from the plant's own trim -- the standalone's
    // formula with the standalone's constants, so the two drivers command
    // the same equivalent airspeed to the same DML.
    const double keas_trim_kt = (airspeed->get_value() / kKtMps) * std::sqrt(density->get_value() / kRhoSlKgM3);

    // The courseline reference for the 13.4 lateral-deviation feedback: the
    // aircraft's *actual* initial geodetic position, as in the standalone.
    const double lat0_rad = latitude->get_value() * kPi / 180.0;
    const double lon0_rad = longitude->get_value() * kPi / 180.0;
    const double course_psi_rad = options.heading0_deg * kPi / 180.0;

    // Lateral deviation from the original courseline, +right, in feet --
    // the standalone's flat-earth formula verbatim.
    const auto deviation_at_ft = [&](double lat_deg, double lon_deg) {
      const double dp_north_m = (lat_deg * kPi / 180.0 - lat0_rad) * kLatDevEarthRadiusM;
      const double dp_east_m = (lon_deg * kPi / 180.0 - lon0_rad) * kLatDevEarthRadiusM * std::cos(lat0_rad);
      return (-dp_north_m * std::sin(course_psi_rad) + dp_east_m * std::cos(course_psi_rad)) * kFtPerM;
    };

    const auto lateral_deviation_ft = [&]() { return deviation_at_ft(latitude->get_value(), longitude->get_value()); };

    std::optional<hemerion::examples::NavFeedback> nav_feedback;
    if (options.feedback != hemerion::examples::Feedback::kTruth)
    {
      nav_feedback.emplace(
          *sim, options.feedback, options.step_s, options.feedback_blend_s, options.feedback_from_start);
    }

    // The command schedule. Written after every step (and once before the
    // first), so the autopilot's step starting at time t sees the commands
    // the standalone's controller sees when its clock reads t.
    const auto write_commands = [&](double time_s) {
      const double t = time_s - options.command_delay_s;
      cmd_alt->set_value(t >= ap_case.alt_step_time_s ? ap_case.alt_cmd_ft : options.alt0_ft);
      const double keas_cmd = std::isnan(ap_case.keas_cmd_kt) ?
                                  keas_trim_kt :
                                  (t >= ap_case.keas_step_time_s ? ap_case.keas_cmd_kt : keas_trim_kt);
      cmd_keas->set_value(keas_cmd);
      cmd_chi->set_value(t >= ap_case.chi_step_time_s ? ap_case.chi_cmd_deg : options.heading0_deg);
      double lat_offset_ft = 0.0;
      if (ap_case.lat_step_ft != 0.0)
      {
        // Feedback too: with --feedback nav the aircraft only knows where it thinks it is.
        const double deviation_ft = nav_feedback && nav_feedback->on_estimate() ?
                                        deviation_at_ft(nav_feedback->latitude_deg(), nav_feedback->longitude_deg()) :
                                        lateral_deviation_ft();
        lat_offset_ft = deviation_ft - (t >= ap_case.lat_step_time_s ? ap_case.lat_step_ft : 0.0);
      }
      cmd_lat->set_value(lat_offset_ft);
    };
    write_commands(0.0);

    TruthLogger truth_log(options.csv_path,
                          *sim,
                          with_drawn_errors({ "f16::out.alt_m",
                                              "f16::out.lat_deg",
                                              "f16::out.lon_deg",
                                              "f16::out.v_north_m_s",
                                              "f16::out.v_east_m_s",
                                              "f16::out.v_down_m_s",
                                              "f16::out.yaw_rad",
                                              "f16::out.pitch_rad",
                                              "f16::out.roll_rad",
                                              "f16::out.p_rad_s",
                                              "f16::out.q_rad_s",
                                              "f16::out.r_rad_s",
                                              "f16::out.vt_m_s",
                                              "f16::out.rho_kg_m3",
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
                                              // The loop itself: what the autopilot commanded the
                                              // surfaces to, and what this host commanded the
                                              // autopilot to -- so a response plot can carry its
                                              // own cause.
                                              "ap::ctrl.el_deg",
                                              "ap::ctrl.ail_deg",
                                              "ap::ctrl.rdr_deg",
                                              "ap::ctrl.pwr_pct",
                                              "ap::cmd.altCmd_ft",
                                              "ap::cmd.keasCmd_kt",
                                              "ap::cmd.baseChiCmd_deg",
                                              "ap::cmd.latOffset_ft",
                                              // What the autopilot flew on: the plant's outputs one step late, or the
                                              // estimate (--feedback).
                                              "ap::fb.alt_m",
                                              "ap::fb.roll_rad",
                                              "ap::fb.pitch_rad",
                                              "ap::fb.yaw_rad",
                                              // What the sensor FMUs were actually given, as in
                                              // the trim example.
                                              "imu::f_x_mps2",
                                              "imu::f_y_mps2",
                                              "imu::f_z_mps2",
                                              "mag::b_x_ut",
                                              "mag::b_y_ut",
                                              "mag::b_z_ut" }));
    write_run_config(options.csv_path, options, ap_case, keas_trim_kt);

    const auto current_keas_kt = [&]() {
      return (airspeed->get_value() / kKtMps) * std::sqrt(density->get_value() / kRhoSlKgM3);
    };

    std::cout << "[cosim] f16:    " << options.f16_fmu.string() << "\n"
              << "[cosim] ap:     " << options.ap_fmu.string() << "\n"
              << "[cosim] gps:    " << options.gps_fmu.string() << "\n"
              << "[cosim] imu:    " << options.imu_fmu.string() << "\n"
              << "[cosim] baro:   " << options.baro_fmu.string() << "\n"
              << "[cosim] mag:    " << options.mag_fmu.string() << "\n"
              << "[cosim] check-case " << options.check_case << ": " << ap_case.summary << "\n"
              << "[cosim] loop: " << options.step_s << " s base step (" << 1.0 / options.step_s
              << " Hz closed loop, one-step transport delay); feedback "
              << hemerion::examples::feedback_name(options.feedback) << "; GPS every " << options.gps_period_s << " s, "
              << options.imu_rate_hz << " Hz IMU; BMP390 and MMC5983MA at the rates the flight computer programs\n"
              << "[cosim] plant: trimmed at " << std::fixed << std::setprecision(6) << options.lat0_deg << " deg N / "
              << options.lon0_deg << " deg E, " << std::defaultfloat << options.alt0_ft << " ft, " << options.vt0_fps
              << " ft/s, heading " << options.heading0_deg << " deg\n"
              << "[cosim] autopilot: holding trim KEAS " << keas_trim_kt << " kt (from the plant's rho and vt)\n"
              << "[cosim] stop " << options.stop_s << " s (the case's longest published reference window)\n";

    const auto wall_start = std::chrono::steady_clock::now();
    hemerion::examples::PacingMonitor pacing(options.realtime_factor, wall_start);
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
    truth_log.write_row(sim->iterations(), sim->time());  // the state at t = 0
    std::optional<hemerion::examples::NavLogger> nav_log;
    if (options.gnc)
    {
      nav_log.emplace(options.nav_csv_path, *sim);
    }
    std::optional<double> on_estimate_since_s;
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
      write_commands(sim->time());
      if (nav_feedback)
      {
        nav_feedback->write();
        if (!on_estimate_since_s && nav_feedback->on_estimate())
        {
          on_estimate_since_s = sim->time();
          std::cout << "[cosim] autopilot on the estimate from t = " << *on_estimate_since_s << " s\n";
        }
        if (!nav_feedback->ready() && sim->time() > 1.0)
        {
          // The aircraft would fly on, on frozen feedback, and the run would look finished.
          throw std::runtime_error("--feedback: no IMU sample reached the GNC FMU in the first second. Buses left over "
                                   "from a killed run do this: remove /dev/shm/hemerion_* on Linux");
        }
      }

      truth_log.write_row(sim->iterations(), sim->time());
      if (nav_log)
      {
        nav_log->write_row();
      }

      if (++print_counter % print_period == 0)
      {
        std::cout << "[cosim] t=" << sim->time() << " s  alt=" << altitude->get_value() << " m ("
                  << altitude->get_value() * kFtPerM << " ft)  keas=" << current_keas_kt()
                  << " kt  hdg=" << yaw->get_value() * 180.0 / kPi << " deg";
        if (ap_case.lat_step_ft != 0.0)
        {
          std::cout << "  latdev=" << lateral_deviation_ft() << " ft";
        }
        std::cout << "\n";
      }
      // Sleeps to the same absolute target as always; also notes how late the step already was.
      pacing.pace(sim->time());
    }

    if (nav_feedback && !on_estimate_since_s)
    {
      std::cout << "[cosim] the estimate was never valid: the autopilot flew on the plant's true state throughout\n";
    }

    // The BMP390 rating diagnostic, as in the trim example -- informational
    // here (all four cases hold ~3 km, comfortably inside the envelope), and
    // zero is that result stated rather than assumed.
    const int baro_conversions = sim->get_int_property("baro::conversions")->get_value();
    const int baro_out_of_rating = sim->get_int_property("baro::conversions_out_of_rating")->get_value();
    if (options.gnc)
    {
      hemerion::examples::write_gnc_summary(*sim, options.nav_csv_path);
    }

    // The response summary: every commanded quantity's final value beside
    // its command, whichever one this case stepped. The verifier judges
    // them; this prints them.
    const double final_alt_ft = altitude->get_value() * kFtPerM;
    const double final_keas_kt = current_keas_kt();
    const double final_hdg_deg = yaw->get_value() * 180.0 / kPi;
    const double final_latdev_ft = lateral_deviation_ft();

    const hemerion::examples::BringUpReport bring_up{
      options.bring_up_timeout_s,
      sim->get_int_property("imu::ready_at_start")->get_value(),
      sim->get_int_property("baro::ready_at_start")->get_value(),
      sim->get_int_property("mag::ready_at_start")->get_value(),
      mag_driven,
    };

    sim->terminate();

    // Whether --rtf held, and by how much it did not: the console and the sidecar, so a run whose
    // arrival stamps are not a clock says so where its logs are read.
    hemerion::examples::print_pacing(std::cout, pacing.report());
    hemerion::examples::append_pacing_to_sidecar(options.csv_path, pacing.report());
    hemerion::examples::print_bring_up(std::cout, bring_up);
    hemerion::examples::append_bring_up_to_sidecar(options.csv_path, bring_up);

    std::cout << "[cosim] done: " << sim->iterations() << " steps of " << options.step_s << " s\n"
              << "[cosim] the BMP390 latched " << baro_conversions << " conversions, " << baro_out_of_rating
              << " outside its rated envelope (300-1250 hPa, -40..+85 degC)\n"
              << "[cosim] response at cut-off (commanded value in brackets):\n"
              << "[cosim]   altitude  " << final_alt_ft << " ft  [" << ap_case.alt_cmd_ft << " ft]\n"
              << "[cosim]   KEAS      " << final_keas_kt << " kt  ["
              << (std::isnan(ap_case.keas_cmd_kt) ? keas_trim_kt : ap_case.keas_cmd_kt) << " kt]\n"
              << "[cosim]   course    " << final_hdg_deg << " deg  [" << ap_case.chi_cmd_deg << " deg]\n"
              << "[cosim]   lat. dev  " << final_latdev_ft << " ft  [" << ap_case.lat_step_ft << " ft right]\n"
              << "[cosim] plant truth written to " << options.csv_path.string() << "\n";
  }
  catch (const std::exception& ex)
  {
    std::cerr << "error: " << ex.what() << "\n";
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
