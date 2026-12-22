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

#include "joint_impedance_controller/impedance_law.hpp"
#include "friction_compensation_controller/friction_table.hpp"
#include "friction_compensation_controller/position_velocity_observer.hpp"

TEST(RestDither, UsesElapsedSecondsAndResetsWhenDisabled)
{
  friction_compensation_controller::RestDither wave;
  for (double hz : {5., 10.}) {
    wave.reset();
    for (int i = 1; i <= 400; ++i) {
      const double t = i / 400.;
      const double expected = 2.4 * std::min(1., t / .5) * std::sin(2. * M_PI * hz * t);
      EXPECT_NEAR(wave.update(2.4, hz, 0., .0025, true), expected, 1e-11);
    }
    EXPECT_DOUBLE_EQ(wave.update(2.4, hz, 0., .0025, false), 0.);
    EXPECT_LE(std::abs(wave.update(2.4, hz, 0., .0025, true)), 2.4 / 200.);
    EXPECT_DOUBLE_EQ(wave.update(2.4, hz, 0., .021, true), 0.);
  }
}

TEST(RestDither, AttenuatesSymmetricallyAndRampsBackAfterMotion)
{
  for (double sign : {-1., 1.}) {
    friction_compensation_controller::RestDither wave;
    for (int i = 0; i < 200; ++i) {
      wave.update(1.4, 10., sign * .003, .0025, true);
    }
    EXPECT_NEAR(wave.update(1.4, 10., sign * .0115, .01, true), .7 * std::sin(.2 * M_PI), 1e-11);
    EXPECT_DOUBLE_EQ(wave.update(1.4, 10., sign * .02, .01, true), 0.);
    EXPECT_LE(std::abs(wave.update(1.4, 10., 0., .01, true)), .028);
    EXPECT_DOUBLE_EQ(wave.update(0., 10., 0., .01, true), 0.);
  }
}

TEST(StaticPoseHold, CapsEffortAndRecoversWithoutWindupInBothDirections)
{
  using omy_joint_impedance::Gains;
  using omy_joint_impedance::ImpedanceLaw;
  using omy_joint_impedance::Output;
  using omy_joint_impedance::Vector;
  Gains gains;
  gains.stiffness.fill(2.);
  gains.integral_gain.fill(1.);
  gains.integral_limit.fill(2.);
  gains.effort_limit.fill(1.);
  ImpedanceLaw law;
  Vector zero{};
  Output out;
  ASSERT_TRUE(law.configure(gains));
  for (double sign : {-1., 1.}) {
    ASSERT_TRUE(law.activate(zero));
    Vector reference{};
    reference.fill(sign);
    ASSERT_TRUE(law.set_reference(reference));
    for (int i = 0; i < 30; ++i) {
      ASSERT_TRUE(law.step(zero, zero, .1, true, out));
    }
    EXPECT_DOUBLE_EQ(out.effort[0], sign);
    EXPECT_DOUBLE_EQ(out.integral[0], 0.);
    reference.fill(.1 * sign);
    ASSERT_TRUE(law.set_reference(reference));
    ASSERT_TRUE(law.step(zero, zero, .1, true, out));
    EXPECT_NEAR(out.integral[0], sign * .01, 1e-12);
    ASSERT_TRUE(law.step(zero, zero, .1, false, out));
    ASSERT_TRUE(law.step(reference, zero, .1, true, out));
    EXPECT_DOUBLE_EQ(out.integral[0], 0.);
  }
}

namespace
{
using friction_compensation_controller::FrictionTable;

FrictionTable example()
{
  FrictionTable t;
  t.speeds = {.1, .5};
  t.gravity = {-5., 5.};
  t.positive = {{2., 4., 6., 8.}, {1., 0., 0., 0., 0., 0., 0., 0.}};
  t.negative = {{1., 3., 5., 7.}, std::vector<double>(8, 0.)};
  t.fraction = .8;
  return t;
}

}  // namespace

TEST(SlidingTable, DirectionAndBilinearInterpolation)
{
  auto t = example();
  t.validate();
  EXPECT_NEAR(t.magnitude(0., .3, 0.), 5., 1e-12);
  EXPECT_NEAR(t.magnitude(0., -.3, 0.), 4., 1e-12);
  EXPECT_NEAR(t.magnitude(0., 4., 10.), 8., 1e-12);
  EXPECT_NEAR(t.magnitude(0., .1, -8.), 2.5, 1e-12);
  EXPECT_DOUBLE_EQ(t.magnitude(0., .1, std::numeric_limits<double>::quiet_NaN()), 0.);
  EXPECT_NEAR(t.magnitude(std::acos(-1.) / 99., .1, -8.), 1.5, 1e-12);
  t.gravity = {0.};
  t.positive.table = {2., 4.};
  t.negative.table = {3., 5.};
  t.validate();
  EXPECT_NEAR(t.magnitude(0., -.3, -19.), 4., 1e-12);
}

TEST(SlidingTable, HighestOrderIsLowSpeedOnly)
{
  auto t = example();
  t.positive.ripple = {0., 0., 0., 0., 0., 0., .3, 0.};
  t.validate();
  EXPECT_NEAR(t.magnitude(0., .04, -5.), 2.3, 1e-12);
  EXPECT_NEAR(t.magnitude(std::acos(-1.) / 1980., .04, -5.), 1.7, 1e-12);
  EXPECT_NEAR(t.magnitude(0., .055, -5.), 2.15, 1e-12);
  EXPECT_NEAR(t.magnitude(0., .07, -5.), 2., 1e-12);
}

TEST(SlidingTable, RejectsInvalidTables)
{
  auto t = example();
  t.speeds[1] = t.speeds[0];
  EXPECT_THROW(t.validate(), std::invalid_argument);
  t = example();
  t.negative.ripple.pop_back();
  EXPECT_THROW(t.validate(), std::invalid_argument);
  t = example();
  t.positive.table[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(t.validate(), std::invalid_argument);
  t = example();
  t.fraction = 1.01;
  EXPECT_THROW(t.validate(), std::invalid_argument);
}

TEST(SlidingAssistance, UsesOnlyMeasuredMotionAndReleasesOnReversal)
{
  using friction_compensation_controller::MotionAssistance;
  using friction_compensation_controller::PositionVelocityObserver;
  MotionAssistance law;
  PositionVelocityObserver observer;
  PositionVelocityObserver::Position q{};
  for (int i = 0; i < 100; ++i) {
    q[0] += .0001;
    const auto v = observer.update(.0025 * i, q);
    const double a =
      law.update(4., .8, v.velocity[0], v.recent_displacement[0], .0025, v.valid);
    if (!v.valid) {
      EXPECT_DOUBLE_EQ(a, 0.);
    }
    if (i > 40) {
      EXPECT_NEAR(a, 3.2, 1e-10);
    }
  }
  EXPECT_DOUBLE_EQ(law.update(4., .8, .04, -.0001, .0025, true), 0.);
  for (int i = 0; i < 8; ++i) {
    EXPECT_DOUBLE_EQ(law.update(4., .8, -.04, -.0001, .0025, true), 0.);
  }
  EXPECT_NEAR(law.update(4., .8, -.04, -.0001, .0025, true), -.32, 1e-10);
  EXPECT_DOUBLE_EQ(law.update(4., .8, -.04, 0., .0025, true), 0.);
  EXPECT_DOUBLE_EQ(law.update(4., .8, .0007, .0001, .0025, true), 0.);
  EXPECT_DOUBLE_EQ(law.update(4., .8, .04, .0001, .0025, false), 0.);
  EXPECT_EQ(observer.update(1., q).status, PositionVelocityObserver::Status::Gap);
}

TEST(SlidingAssistance, UsesSameMotionWindowWithRelativeAndWallTime)
{
  using friction_compensation_controller::PositionVelocityObserver;
  PositionVelocityObserver relative, wall;
  PositionVelocityObserver::Position q{};
  for (int i = 0; i < 800; ++i) {
    const double t = i * .0025;
    q[0] = .02 * std::cos(2. * t);
    const auto a = relative.update(t, q);
    const auto b = wall.update(1.8e9 + t, q);
    if (i >= 20) {
      ASSERT_TRUE(a.valid && b.valid);
      EXPECT_NEAR(a.age, .025, 1e-12);
      EXPECT_NEAR(b.age, .025, 1e-6);
      EXPECT_DOUBLE_EQ(a.recent_displacement[0], b.recent_displacement[0]);
      EXPECT_NEAR(a.velocity[0], b.velocity[0], 1e-6);
    }
  }
}

TEST(SlidingAssistance, IsolatedStepsDoNotEngageButSustainedCrawlDoes)
{
  using friction_compensation_controller::MotionAssistance;
  using friction_compensation_controller::PositionVelocityObserver;
  for (double sign : {-1., 1.}) {
    MotionAssistance law;
    PositionVelocityObserver observer;
    PositionVelocityObserver::Position q{};
    constexpr double tick = 6.283185307179586 / 524288.;
    for (int i = 0; i < 300; ++i) {
      q[0] = sign * tick *
        ((i < 40 ? 0. : 11.) + std::round(std::max(i - 120, 0) * .0025 * .004 / tick));
      const auto v = observer.update(i * .0025, q);
      const auto assist =
        law.update(5., .8, v.velocity[0], v.recent_displacement[0], .0025, v.valid);
      if (i < 120) {
        EXPECT_DOUBLE_EQ(assist, 0.);
      }
      if (i > 175) {
        EXPECT_NEAR(assist, sign * 4., 1e-10);
      }
    }
    EXPECT_DOUBLE_EQ(law.update(5., .8, .004, .001, .1, true), 0.);
    EXPECT_DOUBLE_EQ(law.update(5., .8, .004, .001, .0025, true), 0.);
  }
}
