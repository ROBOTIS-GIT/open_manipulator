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

#include <algorithm>
#include <chrono>
#include <cmath>
#include "open_manipulator_impedance_controller/impedance_controller_base.hpp"

namespace omy_impedance
{
bool InitialMotion::configure(
  const std::vector<double> & targets, double duration, double epsilon)
{
  if (targets.size() % 6 != 0 || !std::isfinite(duration) || duration <= 0. ||
    !std::isfinite(epsilon) || epsilon <= 0. ||
    !std::all_of(targets.begin(), targets.end(), [](double q) {return std::isfinite(q);}))
  {
    return false;
  }
  targets_ = targets;
  duration_ = duration;
  epsilon_ = epsilon;
  elapsed_ = settled_ = 0.;
  index_ = 0;
  wall_ = 0.;
  speed_ = 1.;
  fault_ = Fault::None;
  trim_.fill(0.);
  stall_time_.fill(0.);
  error_.fill(0.);
  return true;
}

Arm InitialMotion::step(const Arm & q, const Arm & v, double dt)
{
  Arm effort{};
  if (complete()) {
    return effort;
  }
  // Startup only. Reach the existing effort caps at a few degrees of lag,
  // before a stationary wrist trips the tracking guard on the whole arm.
  constexpr Arm stiffness{160., 250., 210., 85., 85., 75.};
  constexpr Arm damping{18., 30., 20., 5., 4., 3.};
  constexpr Arm limit{6., 15., 15., 3., 3., 3.};
  if (!failed()) {
    if (wall_ == 0.) {
      start_ = q;
    }
    wall_ += dt;
    // The rest interlock needs 0.5 s of quiet feedback after brake release.
    const bool settling = index_ == 0 && wall_ < .65;
    elapsed_ = std::min(duration_, elapsed_ + (settling ? 0. : speed_ * dt));
    const double u = elapsed_ / duration_;
    const double blend = u * u * u * (10. + u * (-15. + 6. * u));
    const double rate = 30. * u * u * (1. - u) * (1. - u) * speed_ / duration_;
    bool reached = u == 1.;
    double lag = 0.;
    if (dt > .02) {
      fault_ = Fault::Period;
    } else if (wall_ > duration_ + 10.) {
      fault_ = Fault::Timeout;
    }
    for (size_t i = 0; i < 6; ++i) {
      const double target = targets_[index_ + i];
      const double delta = target - start_[i];
      error_[i] = start_[i] + delta * blend - q[i];
      const double gap = std::abs(error_[i]);
      lag = std::max(lag, gap);
      const bool stopped = std::abs(v[i]) < .03;
      reached &= std::abs(target - q[i]) < epsilon_ && stopped;
      stall_time_[i] = gap > .045 && std::abs(v[i]) < .003 ? stall_time_[i] + dt : 0.;
      if (!failed()) {
        if (std::abs(delta) > 3.141593) {
          fault_ = Fault::Range;
        } else if (gap > .15) {
          fault_ = Fault::Tracking;
        } else if (stall_time_[i] > .5) {
          fault_ = Fault::Stall;
        }
      }
      // Only trim residual error at the endpoint. Drop stored torque on
      // motion, reversal or arrival. Never integrate against a blocked path.
      if (u == 1. && gap >= epsilon_ && gap < .045 && stopped) {
        if (trim_[i] * error_[i] < 0.) {
          trim_[i] = 0.;
        }
        trim_[i] = std::clamp(
          trim_[i] + dt * stiffness[i] * error_[i], -.75 * limit[i], .75 * limit[i]);
      } else {
        trim_[i] = 0.;
      }
      effort[i] = stiffness[i] * error_[i] + damping[i] * (delta * rate - v[i]) + trim_[i];
    }
    // Slow the common trajectory clock if one axis falls behind. Wall time
    // and tracking limits stay independent of trajectory progress.
    speed_ = std::clamp((.09 - lag) / .05, 0., 1.);
    settled_ = reached && !failed() ? settled_ + dt : 0.;
    if (failed()) {
      hold_ = q;
    } else if (settled_ >= .1) {
      index_ += 6;
      elapsed_ = settled_ = wall_ = 0.;
      speed_ = 1.;
      trim_.fill(0.);
      stall_time_.fill(0.);
    }
  }
  for (size_t i = 0; i < 6; ++i) {
    if (failed()) {
      constexpr Arm hold_k{60., 80., 60., 20., 10., 5.};
      constexpr Arm hold_d{8., 10., 8., 2., 1., .8};
      effort[i] = hold_k[i] * (hold_[i] - q[i]) - hold_d[i] * v[i];
    }
    effort[i] = std::clamp(effort[i], -limit[i], limit[i]);
  }
  return effort;
}

controller_interface::CallbackReturn ImpedanceControllerBase::on_init()
{
  const auto result = FrictionCompensationController::on_init();
  if (result == controller_interface::CallbackReturn::SUCCESS) {
    get_node()->declare_parameter<std::vector<double>>("startup.positions", std::vector<double>{});
    get_node()->declare_parameter<double>("startup.duration", 10.);
    get_node()->declare_parameter<double>("startup.epsilon", .01);
  }
  return result;
}

controller_interface::CallbackReturn ImpedanceControllerBase::on_activate(
  const rclcpp_lifecycle::State & state)
{
  initialized_.store(false);
  if (!motion_.configure(
      get_node()->get_parameter("startup.positions").as_double_array(),
      get_node()->get_parameter("startup.duration").as_double(),
      get_node()->get_parameter("startup.epsilon").as_double()))
  {
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!motion_.complete()) {
    startup_publisher_ = std::make_unique<StartupPublisher>(
      get_node()->create_publisher<std_msgs::msg::Float64MultiArray>("~/initial_motion", 1));
    startup_publisher_->msg_.data.resize(9);
    publish_elapsed_ = 0.;
  }
  return FrictionCompensationController::on_activate(state);
}

controller_interface::return_type ImpedanceControllerBase::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!motor_ready_.load() || motion_.complete()) {
    const auto result = update_task(time, period);
    initialized_.store(motor_ready_.load() && motion_.complete());
    return result;
  }
  Arm q, v;
  for (size_t i = 0; i < 6; ++i) {
    const auto position = joint_state_interface_[0][i].get().get_optional();
    const auto velocity = joint_state_interface_[1][i].get().get_optional();
    if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity) ||
      !std::isfinite(period.seconds()) || period.seconds() <= 0.)
    {
      return controller_interface::return_type::ERROR;
    }
    q[i] = *position;
    v[i] = *velocity;
  }
  friction_compensation_controller::EffortReference command;
  command.values = motion_.step(q, v, period.seconds());
  publish_elapsed_ += period.seconds();
  if (publish_elapsed_ >= .1 && startup_publisher_->trylock()) {
    auto & data = startup_publisher_->msg_.data;
    data[0] = static_cast<double>(motion_.fault());
    data[1] = static_cast<double>(motion_.stage());
    data[2] = motion_.progress();
    std::copy(motion_.error().begin(), motion_.error().end(), data.begin() + 3);
    startup_publisher_->unlockAndPublish();
    publish_elapsed_ = 0.;
  }
  command.stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  command.sequence = external_effort_sequence_.fetch_add(1) + 1;
  *external_effort_buffer_.readFromRT() = command;
  return FrictionCompensationController::update(time, period);
}
}  // namespace omy_impedance
