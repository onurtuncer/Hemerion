// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file nav_feedback.hpp
/// @brief The autopilot's feedback taken from the GNC FMU instead of the plant (`--feedback`).
///
/// | `ap::fb.*`                  | `truth` | `nav`                          | `nav-inertial`                     |
/// |-----------------------------|---------|--------------------------------|------------------------------------|
/// | altitude, attitude          | plant   | estimate, blended              | estimate, blended                  |
/// | body rates                  | plant   | gyro sample less its bias      | gyro sample less its bias          |
/// | airspeed, alpha, beta       | plant   | plant: ideal air data          | estimated velocity and attitude    |
/// | air density                 | plant   | plant: ideal air data          | BMP390 pressure and temperature    |
///
/// Hemerion decodes no air-data sensor yet, hence the two modes. `nav-inertial` takes the velocity over the ground for
/// the velocity through the air, which holds in still air alone.
///
/// Values are written between steps, so they reach the autopilot when an Ecos connection would have delivered them. The
/// estimate itself is one step older than the plant's outputs: the IMU samples the state the plant left the step
/// before.

/// **Blending (`--feedback-blend`).** Each GNSS update corrects the estimate in one step, the yaw by up to 0.2 deg. The
/// autopilot asks for 10 deg of bank per degree of track error, so such a step drives the ailerons to their stops. The
/// attitude and the altitude therefore reach the autopilot through BlendedPose: carried forward by the corrected gyro
/// and the estimated vertical speed at full rate, without lag, and drawn to the estimate with a time constant.
///
/// **Validity (`--feedback-from`).** Until the GNC FMU declares its estimate valid (`nav_valid`), every value comes
/// from the plant, over the same connections as with `truth`: it stands in for whatever flies the aircraft while the
/// filter aligns. The blending starts from there, so the change to the estimate is not a step. With `start` the
/// estimate is used from its first sample on.

#pragma once

#include "ecos/model_instance.hpp"
#include "ecos/structure/simulation_structure.hpp"

#include "blended_pose.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace hemerion::examples
{

/// Where the autopilot's feedback comes from.
enum class Feedback
{
  kTruth,
  kNav,          ///< estimate and gyro; air data ideal
  kNavInertial,  ///< estimate, gyro and barometer alone
};

[[nodiscard]] inline Feedback feedback_from(std::string_view name)
{
  if (name == "truth")
  {
    return Feedback::kTruth;
  }
  if (name == "nav")
  {
    return Feedback::kNav;
  }
  if (name == "nav-inertial")
  {
    return Feedback::kNavInertial;
  }
  throw std::invalid_argument("--feedback must be truth, nav or nav-inertial");
}

[[nodiscard]] constexpr const char* feedback_name(Feedback feedback)
{
  switch (feedback)
  {
    case Feedback::kNav:
      return "nav";
    case Feedback::kNavInertial:
      return "nav-inertial";
    case Feedback::kTruth:
      break;
  }
  return "truth";
}

/// Connects to the autopilot the plant outputs this mode takes from the plant: all of them, unless it flies on the
/// estimate from the start. Ecos transfers a connection at the end of a step, so what NavFeedback writes between two
/// steps overrides it.
inline void connect_plant_feedback(ecos::simulation_structure& ss, Feedback feedback, bool from_start)
{
  if (!from_start)
  {
    feedback = Feedback::kTruth;
  }
  const auto connect = [&ss](const std::string& name) {
    const std::string from = "f16::out." + name;
    const std::string to = "ap::fb." + name;
    ss.make_connection<double>(from.c_str(), to.c_str());
  };
  if (feedback != Feedback::kNavInertial)
  {
    for (const char* name : { "vt_m_s", "rho_kg_m3", "alpha_deg", "beta_deg" })
    {
      connect(name);
    }
  }
  if (feedback == Feedback::kTruth)
  {
    for (const char* name : { "alt_m", "roll_rad", "pitch_rad", "yaw_rad", "p_rad_s", "q_rad_s", "r_rad_s" })
    {
      connect(name);
    }
  }
}

/// Airspeed [m/s], angle of attack and sideslip [rad] of a body moving at `v_ned` through still air.
struct AirData
{
  double vt_m_s = 0.0;
  double alpha_rad = 0.0;
  double beta_rad = 0.0;
};

[[nodiscard]] inline AirData still_air_data(const std::array<double, 3>& v_ned, double yaw, double pitch, double roll)
{
  // v_body = R_x(roll) R_y(pitch) R_z(yaw) v_ned, one rotation at a time.
  const double x1 = (std::cos(yaw) * v_ned[0]) + (std::sin(yaw) * v_ned[1]);
  const double y1 = (std::cos(yaw) * v_ned[1]) - (std::sin(yaw) * v_ned[0]);
  const double u = (std::cos(pitch) * x1) - (std::sin(pitch) * v_ned[2]);
  const double z2 = (std::sin(pitch) * x1) + (std::cos(pitch) * v_ned[2]);
  const double v = (std::cos(roll) * y1) + (std::sin(roll) * z2);
  const double w = (std::cos(roll) * z2) - (std::sin(roll) * y1);
  const double vt = std::sqrt((u * u) + (v * v) + (w * w));
  return { vt, std::atan2(w, u), vt > 0.0 ? std::asin(std::clamp(v / vt, -1.0, 1.0)) : 0.0 };
}

/// Writes the autopilot's feedback from the GNC FMU's outputs. Needs the `gnc` model.
class NavFeedback
{
public:
  /// @param step_s  communication step  @param blend_s  time constant of the blending; 0 for the raw estimate
  /// @param from_start  use the estimate before it is valid too
  NavFeedback(const ecos::simulation& sim, Feedback feedback, double step_s, double blend_s, bool from_start)
    : inertial_air_data_(feedback == Feedback::kNavInertial)
    , step_s_(step_s)
    , blend_s_(blend_s)
    , from_start_(from_start)
    , autopilot_(sim.get_instance("ap"))
    , valid_(integer(sim, "gnc::nav_valid"))
    , imu_count_(integer(sim, "gnc::imu_count"))
    , baro_count_(integer(sim, "gnc::baro_count"))
    , latitude_(real(sim, "gnc::lat_deg"))
    , longitude_(real(sim, "gnc::lon_deg"))
    , altitude_(real(sim, "gnc::alt_m"))
    , yaw_(real(sim, "gnc::yaw_rad"))
    , pitch_(real(sim, "gnc::pitch_rad"))
    , roll_(real(sim, "gnc::roll_rad"))
    , pressure_(real(sim, "gnc::baro_p_pa"))
    , temperature_(real(sim, "gnc::baro_temp_c"))
    , velocity_{ real(sim, "gnc::v_north_m_s"), real(sim, "gnc::v_east_m_s"), real(sim, "gnc::v_down_m_s") }
    , gyro_{ real(sim, "gnc::imu_p_rad_s"), real(sim, "gnc::imu_q_rad_s"), real(sim, "gnc::imu_r_rad_s") }
    , bias_{ real(sim, "gnc::bg_x_rad_s"), real(sim, "gnc::bg_y_rad_s"), real(sim, "gnc::bg_z_rad_s") }
    , plant_altitude_(real(sim, "f16::out.alt_m"))
    , plant_yaw_(real(sim, "f16::out.yaw_rad"))
    , plant_pitch_(real(sim, "f16::out.pitch_rad"))
    , plant_roll_(real(sim, "f16::out.roll_rad"))
    , fb_altitude_(real(sim, "ap::fb.alt_m"))
    , fb_yaw_(real(sim, "ap::fb.yaw_rad"))
    , fb_pitch_(real(sim, "ap::fb.pitch_rad"))
    , fb_roll_(real(sim, "ap::fb.roll_rad"))
    , fb_airspeed_(real(sim, "ap::fb.vt_m_s"))
    , fb_density_(real(sim, "ap::fb.rho_kg_m3"))
    , fb_alpha_(real(sim, "ap::fb.alpha_deg"))
    , fb_beta_(real(sim, "ap::fb.beta_deg"))
    , fb_rate_{ real(sim, "ap::fb.p_rad_s"), real(sim, "ap::fb.q_rad_s"), real(sim, "ap::fb.r_rad_s") }
  {
    if (autopilot_ == nullptr)
    {
      throw std::runtime_error("--feedback: no model ap");
    }
  }

  /// True once an IMU sample has given an estimate.
  [[nodiscard]] bool ready() const { return imu_count_->get_value() > 0; }
  /// True while the autopilot flies on the estimate: from when it is valid on, or from its first sample.
  [[nodiscard]] bool on_estimate() const { return ready() && (from_start_ || valid_->get_value() != 0); }
  [[nodiscard]] double latitude_deg() const { return latitude_->get_value(); }
  [[nodiscard]] double longitude_deg() const { return longitude_->get_value(); }

  void write()
  {
    if (!on_estimate())
    {
      // With from_start, the few steps before the first sample keep the start-up values, as they always did.
      if (!from_start_)
      {
        follow_plant();
      }
      return;
    }
    const std::array<double, 3> velocity = { velocity_[0]->get_value(),
                                             velocity_[1]->get_value(),
                                             velocity_[2]->get_value() };
    std::array<double, 3> rate{};
    for (std::size_t i = 0; i < 3; ++i)
    {
      rate[i] = gyro_[i]->get_value() - bias_[i]->get_value();
      fb_rate_[i]->set_value(rate[i]);
    }
    pose_.update(BlendedPose::from_euler(yaw_->get_value(), pitch_->get_value(), roll_->get_value()),
                 altitude_->get_value(),
                 rate,
                 velocity[2],
                 step_s_,
                 blend_s_);
    fb_altitude_->set_value(pose_.altitude());
    fb_yaw_->set_value(pose_.yaw());
    fb_pitch_->set_value(pose_.pitch());
    fb_roll_->set_value(pose_.roll());
    if (inertial_air_data_)
    {
      write_air_data(velocity);
    }
    if (!from_start_)
    {
      // Now, not at the next step, so that the truth log has what the autopilot flies on, not the plant's values that
      // the connections have just delivered.
      autopilot_->get_properties().apply_sets();
      autopilot_->get_properties().apply_gets();
    }
  }

private:
  void write_air_data(const std::array<double, 3>& velocity)
  {
    constexpr double kDegPerRad = 180.0 / std::numbers::pi;
    const AirData air = still_air_data(velocity, pose_.yaw(), pose_.pitch(), pose_.roll());
    fb_airspeed_->set_value(air.vt_m_s);
    fb_alpha_->set_value(air.alpha_rad * kDegPerRad);
    fb_beta_->set_value(air.beta_rad * kDegPerRad);
    if (baro_count_->get_value() > 0)
    {
      constexpr double kGasConstantAir = 287.05287;  // J/(kg K), dry air
      fb_density_->set_value(pressure_->get_value() / (kGasConstantAir * (temperature_->get_value() + 273.15)));
    }
  }

  /// Follow the plant, so the blending starts from what the autopilot flies on.
  void follow_plant()
  {
    pose_.set(BlendedPose::from_euler(plant_yaw_->get_value(), plant_pitch_->get_value(), plant_roll_->get_value()),
              plant_altitude_->get_value());
  }

  using Real = ecos::property_t<double>*;
  using Integer = ecos::property_t<int>*;

  static Real real(const ecos::simulation& sim, const std::string& name)
  {
    return found(sim.get_real_property(name.c_str()), name);
  }
  static Integer integer(const ecos::simulation& sim, const std::string& name)
  {
    return found(sim.get_int_property(name.c_str()), name);
  }
  template <typename Property>
  static Property* found(Property* property, const std::string& name)
  {
    if (property == nullptr)
    {
      throw std::runtime_error("--feedback: no variable " + name);
    }
    return property;
  }

  bool inertial_air_data_;
  double step_s_;
  double blend_s_;
  bool from_start_;
  ecos::model_instance* autopilot_;
  BlendedPose pose_;
  Integer valid_;
  Integer imu_count_;
  Integer baro_count_;
  Real latitude_;
  Real longitude_;
  Real altitude_;
  Real yaw_;
  Real pitch_;
  Real roll_;
  Real pressure_;
  Real temperature_;
  std::array<Real, 3> velocity_;
  std::array<Real, 3> gyro_;
  std::array<Real, 3> bias_;
  Real plant_altitude_;
  Real plant_yaw_;
  Real plant_pitch_;
  Real plant_roll_;
  Real fb_altitude_;
  Real fb_yaw_;
  Real fb_pitch_;
  Real fb_roll_;
  Real fb_airspeed_;
  Real fb_density_;
  Real fb_alpha_;
  Real fb_beta_;
  std::array<Real, 3> fb_rate_;
};

}  // namespace hemerion::examples
