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

#ifndef JOINT_CONTACT_CONTROLLER__CONTACT_LAW_HPP_
#define JOINT_CONTACT_CONTROLLER__CONTACT_LAW_HPP_
#include <Eigen/Core>
#include <memory>
#include <limits>

namespace omy_contact
{
using Vector = Eigen::Matrix<double, 6, 1>;
using Matrix = Eigen::Matrix<double, 6, 6>;

struct Settings
{
  Vector stiffness{(Vector() << 5., 5., 4., 2., 1., .8).finished()};
  Vector damping{(Vector() << 2., 2., 1.5, .5, .3, .2).finished()};
  Vector inner_stiffness{(Vector() << 60., 80., 60., 15., 10., 5.).finished()};
  Vector inner_damping{(Vector() << 8., 10., 8., 2., 1., .8).finished()};
  Vector task_limit{(Vector() << 2., 3., 2., 1., .6, .4).finished()};
  Vector correction_limit{(Vector() << 4., 6., 4., 1.5, 1., .8).finished()};
  Vector motion_limit{(Vector() << 6., 8., 6., 2., 1.5, 1.).finished()};
  Vector nominal_error{Vector::Constant(.04)};
  double error_slack_weight{1.};
  double max_period{.01};
  double solver_tolerance{1e-5};
  int solver_iterations{400};
};

struct Result
{
  Vector nominal_position{Vector::Zero()}, nominal_velocity{Vector::Zero()};
  Vector acceleration{Vector::Zero()}, task{Vector::Zero()}, correction{Vector::Zero()};
  Vector effort{Vector::Zero()}, error_slack{Vector::Zero()};
  bool reduced_solve{false};
  int solver_status{0}, iterations{0};
  // 0 OK; 1 invalid state/model/dt; 2 infeasible hard bounds; 3 solver failure.
  int failure{0};
  double solve_time_s{0.};
  double primal_residual{std::numeric_limits<double>::quiet_NaN()};
  double dual_residual{std::numeric_limits<double>::quiet_NaN()};
  Vector predicted_error{Vector::Zero()};  // Before the QP acceleration and slack.
};

// Pure torque-control core. Allocations/OSQP setup occur only in configure().
// The real plant is gravity/friction compensated by the caller. The nominal
// plant retains full inertia/Coriolis; residual errors are not labelled friction.
class ContactLaw
{
public:
  ContactLaw();
  ~ContactLaw();
  ContactLaw(const ContactLaw &) = delete;
  ContactLaw & operator=(const ContactLaw &) = delete;
  bool configure(const Settings & settings);
  bool activate(const Vector & q, const Vector & velocity);
  bool step(
    const Vector & q, const Vector & velocity, const Vector & goal,
    const Matrix & inertia, const Vector & coriolis, double dt, Result & out,
    const Vector & feedforward = Vector::Zero());
  const Vector & position() const {return position_;}
  const Vector & velocity() const {return velocity_;}

private:
  bool solve_full(
    const Matrix & weight, const Vector & gradient, const Vector & lo, const Vector & hi,
    const Vector & soft_lo, const Vector & soft_hi, const Vector & free_acceleration,
    Vector & a, Result & out);
  struct Solver;
  std::unique_ptr<Solver> solver_;
  Settings settings_;
  Vector position_{Vector::Zero()}, velocity_{Vector::Zero()};
  bool active_{false};
};
}  // namespace omy_contact

#endif  // JOINT_CONTACT_CONTROLLER__CONTACT_LAW_HPP_
