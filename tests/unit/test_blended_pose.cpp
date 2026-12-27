// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------
// The pose the autopilot flies on (examples/f16_autopilot_ecos/blended_pose.hpp): when the feedback changes from the
// plant to an estimate that disagrees with it, the autopilot must see no step, and the estimate soon after.
#include <cmath>
#include <numbers>
#include <print>

#include "blended_pose.hpp"

namespace
{

using hemerion::examples::BlendedPose;

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kDt = 0.004;
constexpr double kTau = 1.0;

int& failures()
{
  static int count = 0;
  return count;
}

void check(bool ok, const char* what)
{
  if (!ok)
  {
    std::println("FAIL: {}", what);
    ++failures();
  }
}

bool near(double a, double b, double tolerance) { return std::fabs(a - b) <= tolerance; }

/// Level flight on the plant, then an estimate 3 deg off in yaw, 1 deg in roll and 10 m in height.
void test_change_of_source_is_not_a_step()
{
  const auto plant = BlendedPose::from_euler(45.0 * kDeg, 2.0 * kDeg, 0.0);
  const auto estimate = BlendedPose::from_euler(48.0 * kDeg, 2.0 * kDeg, 1.0 * kDeg);
  BlendedPose pose;
  pose.set(plant, 3000.0);
  check(near(pose.yaw(), 45.0 * kDeg, 1e-12) && pose.altitude() == 3000.0, "the plant's pose is taken as it is");

  pose.update(estimate, 3010.0, {}, 0.0, kDt, kTau);
  check(near(pose.yaw(), 45.0 * kDeg, 0.02 * kDeg), "no step in yaw at the change");
  check(near(pose.roll(), 0.0, 0.01 * kDeg), "no step in roll at the change");
  check(near(pose.altitude(), 3000.0, 0.05), "no step in altitude at the change");

  for (int i = 1; i < 250; ++i)
    pose.update(estimate, 3010.0, {}, 0.0, kDt, kTau);
  check(near(pose.yaw(), (48.0 - 3.0 / std::numbers::e) * kDeg, 0.05 * kDeg), "one time constant after 1 s");
  for (int i = 0; i < 2000; ++i)
    pose.update(estimate, 3010.0, {}, 0.0, kDt, kTau);
  check(near(pose.yaw(), 48.0 * kDeg, 0.01 * kDeg) && near(pose.roll(), 1.0 * kDeg, 0.01 * kDeg) &&
            near(pose.altitude(), 3010.0, 0.05),
        "on the estimate in the end");
}

/// Without a pose to start from, and without blending, the estimate is taken as it is.
void test_estimate_as_it_is()
{
  const auto estimate = BlendedPose::from_euler(48.0 * kDeg, 2.0 * kDeg, 1.0 * kDeg);
  BlendedPose fresh;
  fresh.update(estimate, 3010.0, {}, 0.0, kDt, kTau);
  check(near(fresh.yaw(), 48.0 * kDeg, 1e-12) && fresh.altitude() == 3010.0, "first estimate");
  BlendedPose raw;
  raw.set(BlendedPose::from_euler(0.0, 0.0, 0.0), 0.0);
  raw.update(estimate, 3010.0, {}, 0.0, kDt, 0.0);
  check(near(raw.yaw(), 48.0 * kDeg, 1e-12) && raw.altitude() == 3010.0, "no blending");
}

}  // namespace

int main()
{
  test_change_of_source_is_not_a_step();
  test_estimate_as_it_is();
  std::println("test_blended_pose: {} failures", failures());
  return failures() == 0 ? 0 : 1;
}
