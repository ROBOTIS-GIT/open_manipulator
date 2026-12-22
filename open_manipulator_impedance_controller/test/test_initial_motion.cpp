// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>
#include <cmath>
#include "open_manipulator_impedance_controller/impedance_controller_base.hpp"

namespace omy_impedance
{
TEST(InitialMotion, MeasuredHomeThenReady)
{
  InitialMotion motion;
  const Arm ready{0., -1.5708, 2.6529, -1.0821, 1.5708, 0.};
  std::vector<double> steps(6, 0.);
  steps.insert(steps.end(), ready.begin(), ready.end());
  ASSERT_TRUE(motion.configure(steps, 10., .01));
  Arm q = ready;
  Arm velocity{};
  for (int stage = 0; stage < 2; ++stage) {
    for (int k = 0; k < 4400 && motion.stage() == static_cast<size_t>(stage); ++k) {
      const double u = motion.progress();
      const double blend = u * u * u * (10. - 15. * u + 6. * u * u);
      for (size_t i = 0; i < 6; ++i) {
        q[i] = ready[i] * (stage == 0 ? 1. - blend : blend);
        velocity[i] = ready[i] * (stage == 0 ? -3. : 3.) * u * u * (1. - u) * (1. - u);
      }
      if (!motion.complete()) {
        const auto command = motion.step(q, velocity, .0025);
        for (double value : command) {
          ASSERT_TRUE(std::isfinite(value));
        }
      }
      ASSERT_FALSE(motion.failed());
    }
    EXPECT_EQ(motion.complete(), stage == 1);
  }
}

TEST(InitialMotion, StalledFollowerDoesNotHandOff)
{
  InitialMotion motion;
  ASSERT_TRUE(motion.configure({0., 0., 1., 0., 0., 0.}, 10., .01));
  for (int k = 0; k < 8500; ++k) {
    motion.step({}, {}, .0025);
  }
  EXPECT_EQ(motion.fault(), InitialMotion::Fault::Stall);
  EXPECT_FALSE(motion.complete());
  EXPECT_EQ(motion.step({}, {}, .0025), Arm{});
}

TEST(InitialMotion, FoldedArmWithDryFriction)
{
  // Independent joint inertias and Coulomb friction, after gravity cancellation.
  // Unlike an ideal trajectory replay this requires the command to move the plant.
  const Arm ready{0., -1.5708, 2.6529, -1.0821, 1.5708, 0.};
  constexpr Arm inertia{1., 2., .6, .1, .06, .03};
  constexpr Arm friction{5.7, 4., 3., 2.7, 2.8, 2.2};
  constexpr Arm limit{6., 15., 15., 3., 3., 3.};
  constexpr double dt = .0025;
  for (bool dither : {false, true}) {
    InitialMotion motion;
    std::vector<double> targets(6, 0.);
    targets.insert(targets.end(), ready.begin(), ready.end());
    ASSERT_TRUE(motion.configure(targets, 10., .01));
    Arm q{.013, -1.62, 2.69, -.93, 1.54, .053};
    Arm v{};
    std::array<friction_compensation_controller::MotionAssistance, 6> sliding;
    std::array<friction_compensation_controller::RestDither, 6> rest;
    for (int k = 0; k < 16000 && !motion.complete(); ++k) {
      const auto stage = motion.stage();
      const auto effort = motion.step(q, v, dt);
      ASSERT_FALSE(motion.failed());
      for (size_t i = 0; i < 6; ++i) {
        ASSERT_LE(std::abs(effort[i]), limit[i]);
        if (motion.stage() != stage) {
          EXPECT_NEAR(q[i], targets[stage * 6 + i], .01);
          EXPECT_LT(std::abs(v[i]), .03);
        }
        const auto assist = sliding[i].update(
          friction[i], .95, v[i], v[i] * dt, dt, k >= 200);
        const auto oscillation = rest[i].update(
          i == 0 || i == 3 ? 2.4 : 1.4, i == 1 || i == 2 ? 5. : 10.,
          v[i], dt, dither && k >= 200);
        const double speed = v[i] + dt * (effort[i] + assist + oscillation) / inertia[i];
        v[i] = std::copysign(
          std::max(0., std::abs(speed) - dt * friction[i] / inertia[i]), speed);
        q[i] += dt * v[i];
      }
    }
    EXPECT_TRUE(motion.complete());
  }
}

TEST(InitialMotion, TrackingAndPeriodProtection)
{
  InitialMotion motion;
  ASSERT_TRUE(motion.configure(std::vector<double>(6), 10., .01));
  motion.step({}, {}, .021);
  EXPECT_EQ(motion.fault(), InitialMotion::Fault::Period);
  ASSERT_TRUE(motion.configure(std::vector<double>(6), 10., .01));
  motion.step({}, {}, .0025);
  motion.step({0., 0., .151, 0., 0., 0.}, {}, .0025);
  EXPECT_EQ(motion.fault(), InitialMotion::Fault::Tracking);
}
}  // namespace omy_impedance
