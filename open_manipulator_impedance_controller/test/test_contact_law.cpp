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
#include <algorithm>
#include <cmath>
#include "joint_contact_controller/contact_law.hpp"

namespace omy_contact
{
TEST(ContactLaw, SustainedContactAtCorrectionLimit)
{
  Settings s;
  s.stiffness.setConstant(30.);
  s.damping.setConstant(5.);
  s.inner_stiffness.setConstant(400.);
  s.inner_damping.setConstant(25.);
  s.task_limit << 3., 3., 3., 1.5, 1.5, 1.5;
  s.correction_limit << 6., 15., 15., 3., 3., 3.;
  s.motion_limit << 8., 18., 18., 4., 4., 4.;
  Matrix m;
  m <<
    .291077, .098973, -.033288, -.014612, .014219, .001496,
    .098973, .465080, .189451, .037684, .001072, .000106,
    -.033288, .189451, .365556, .081058, .001774, .000187,
    -.014612, .037684, .081058, .041052, .000613, .000114,
    .014219, .001072, .001774, .000613, .015067, .000243,
    .001496, .000106, .000187, .000114, .000243, .010672;
  Vector q, goal, offset;
  q << -.259, -.263, 2.105, .076, 1.471, .044;
  goal << 0., -.272, 1.416, -.006, 1.478, .044;
  offset << .0125, -.01, -.0375, -.00625, .00615, 0.;
  ContactLaw law;
  ASSERT_TRUE(law.configure(s));
  ASSERT_TRUE(law.activate(q + offset, Vector::Zero()));
  Result r;
  for (int i = 0; i < 4000; ++i) {
    ASSERT_TRUE(law.step(q, Vector::Zero(), goal, m, Vector::Zero(), .0025, r));
    EXPECT_LE((r.effort.cwiseAbs() - s.motion_limit).maxCoeff(), 1e-9);
    EXPECT_LE((r.correction.cwiseAbs() - s.correction_limit).maxCoeff(), 1e-9);
    EXPECT_LT(r.effort[2], -17.99);
    EXPECT_LE(r.dual_residual, 10. * s.solver_tolerance);
  }
}

TEST(ContactLaw, SoftErrorPenaltyHasAnalyticSolution)
{
  for (double w : {.01, 1., 10.}) {
    Settings s;
    s.error_slack_weight = w;
    s.solver_iterations = 1;
    s.nominal_error.setConstant(.0001);
    s.task_limit.setConstant(10.);
    s.correction_limit.setConstant(10.);
    s.motion_limit.setConstant(20.);
    ContactLaw law;
    ASSERT_TRUE(law.configure(s));
    ASSERT_TRUE(law.activate(Vector::Zero(), Vector::Zero()));
    Vector input;
    input << -5., -2., -.5, .5, 2., 5.;
    Result r;
    ASSERT_TRUE(law.step(
      Vector::Zero(), Vector::Zero(), Vector::Zero(), Matrix::Identity(),
      Vector::Zero(), .01, r, input));
    ASSERT_TRUE(r.reduced_solve);
    for (int i = 0; i < 6; ++i) {
      const double edge = std::clamp(input[i], -1., 1.);
      const double expected = edge + (input[i] - edge) / (1. + w);
      EXPECT_NEAR(r.acceleration[i], expected, 1e-10);
      EXPECT_NEAR(r.error_slack[i], .0001 * std::abs(expected - edge), 1e-12);
    }
  }
}

TEST(ContactLaw, InfeasibleTorqueAndBadPeriodDoNotAdvanceState)
{
  ContactLaw law;
  ASSERT_TRUE(law.configure(Settings{}));
  ASSERT_TRUE(law.activate(Vector::Zero(), Vector::Zero()));
  Result r;
  EXPECT_FALSE(law.step(
    Vector::Zero(), Vector::Zero(), Vector::Zero(), Matrix::Identity(),
    Vector::Zero(), .0025, r, Vector::Constant(100.)));
  EXPECT_EQ(r.failure, 2);
  EXPECT_FALSE(law.step(
    Vector::Zero(), Vector::Zero(), Vector::Zero(), Matrix::Identity(),
    Vector::Zero(), .02, r));
  EXPECT_EQ(r.failure, 1);
  EXPECT_TRUE(law.position().isZero());
  EXPECT_TRUE(law.velocity().isZero());
}
}  // namespace omy_contact
