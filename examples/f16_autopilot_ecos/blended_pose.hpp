// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file blended_pose.hpp
/// @brief Attitude and altitude for the autopilot that follow an estimate without its steps (nav_feedback.hpp).

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace hemerion::examples
{

/// Attitude (NED from body) and altitude that follow the estimate without its steps.
class BlendedPose
{
public:
  using Matrix = std::array<std::array<double, 3>, 3>;
  using Vector = std::array<double, 3>;

  /// Take an attitude and altitude as they are: what the next update() starts from.
  void set(const Matrix& attitude, double altitude)
  {
    attitude_ = attitude;
    altitude_ = altitude;
    started_ = true;
  }

  /// One step of `dt` seconds with body rates `w` [rad/s] and vertical speed `v_down` [m/s], then towards the estimate
  /// by dt / tau of the difference. tau = 0, and the first call, take the estimate as it is.
  void update(const Matrix& estimate, double altitude, const Vector& w, double v_down, double dt, double tau)
  {
    if (!started_ || !(tau > 0.0))
    {
      set(estimate, altitude);
      return;
    }
    const double gain = std::min(dt / tau, 1.0);
    attitude_ = multiply(attitude_, rotation({ w[0] * dt, w[1] * dt, w[2] * dt }));
    Matrix error{};  // attitude^T estimate
    for (std::size_t r = 0; r < 3; ++r)
    {
      for (std::size_t c = 0; c < 3; ++c)
      {
        for (std::size_t k = 0; k < 3; ++k)
        {
          error[r][c] += attitude_[k][r] * estimate[k][c];
        }
      }
    }
    const Vector axis = { 0.5 * (error[2][1] - error[1][2]),
                          0.5 * (error[0][2] - error[2][0]),
                          0.5 * (error[1][0] - error[0][1]) };
    const double sine = std::sqrt((axis[0] * axis[0]) + (axis[1] * axis[1]) + (axis[2] * axis[2]));
    const double scale = sine > 1e-9 ? gain * std::asin(std::min(sine, 1.0)) / sine : gain;
    attitude_ = multiply(attitude_, rotation({ axis[0] * scale, axis[1] * scale, axis[2] * scale }));
    altitude_ -= v_down * dt;
    altitude_ += (altitude - altitude_) * gain;
  }

  [[nodiscard]] double yaw() const { return std::atan2(attitude_[1][0], attitude_[0][0]); }
  [[nodiscard]] double pitch() const { return -std::asin(std::clamp(attitude_[2][0], -1.0, 1.0)); }
  [[nodiscard]] double roll() const { return std::atan2(attitude_[2][1], attitude_[2][2]); }
  [[nodiscard]] double altitude() const { return altitude_; }

  /// NED from body, from yaw, pitch and roll [rad].
  [[nodiscard]] static Matrix from_euler(double yaw, double pitch, double roll)
  {
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    return { { { cy * cp, (cy * sp * sr) - (sy * cr), (cy * sp * cr) + (sy * sr) },
               { sy * cp, (sy * sp * sr) + (cy * cr), (sy * sp * cr) - (cy * sr) },
               { -sp, cp * sr, cp * cr } } };
  }

private:
  static Matrix multiply(const Matrix& a, const Matrix& b)
  {
    Matrix out{};
    for (std::size_t r = 0; r < 3; ++r)
    {
      for (std::size_t c = 0; c < 3; ++c)
      {
        out[r][c] = (a[r][0] * b[0][c]) + (a[r][1] * b[1][c]) + (a[r][2] * b[2][c]);
      }
    }
    return out;
  }

  /// The rotation by the vector v [rad] (Rodrigues).
  static Matrix rotation(const Vector& v)
  {
    const double angle = std::sqrt((v[0] * v[0]) + (v[1] * v[1]) + (v[2] * v[2]));
    const double a = angle > 1e-9 ? std::sin(angle) / angle : 1.0;
    const double b = angle > 1e-9 ? (1.0 - std::cos(angle)) / (angle * angle) : 0.5;
    const double c = std::cos(angle);
    return { { { c + (b * v[0] * v[0]), (b * v[0] * v[1]) - (a * v[2]), (b * v[0] * v[2]) + (a * v[1]) },
               { (b * v[0] * v[1]) + (a * v[2]), c + (b * v[1] * v[1]), (b * v[1] * v[2]) - (a * v[0]) },
               { (b * v[0] * v[2]) - (a * v[1]), (b * v[1] * v[2]) + (a * v[0]), c + (b * v[2] * v[2]) } } };
  }

  bool started_ = false;
  Matrix attitude_{};
  double altitude_ = 0.0;
};

}  // namespace hemerion::examples
