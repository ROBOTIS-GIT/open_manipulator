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

#ifndef OPEN_MANIPULATOR_IMPEDANCE_CONTROLLER__IMPEDANCE_CONTROLLER_BASE_HPP_
#define OPEN_MANIPULATOR_IMPEDANCE_CONTROLLER__IMPEDANCE_CONTROLLER_BASE_HPP_

#include <array>
#include "std_msgs/msg/float64_multi_array.hpp"
#include <vector>
#include "friction_compensation_controller/friction_compensation_controller.hpp"

namespace omy_impedance
{
using Arm = std::array<double, 6>;

class InitialMotion
{
public:
  bool configure(const std::vector<double> & targets, double duration, double epsilon);
  bool complete() const {return index_ == targets_.size();}
  enum class Fault {None, Period, Range, Tracking, Stall, Timeout};
  bool failed() const {return fault_ != Fault::None;}
  Fault fault() const {return fault_;}
  size_t stage() const {return index_ / 6;}
  double progress() const {return elapsed_ / duration_;}
  const Arm & error() const {return error_;}
  Arm step(const Arm & q, const Arm & v, double dt);

private:
  std::vector<double> targets_;
  Arm start_{}, hold_{}, error_{}, trim_{}, stall_time_{};
  size_t index_{0};
  double duration_{0.}, epsilon_{0.}, elapsed_{0.}, settled_{0.};
  double wall_{0.}, speed_{1.};
  Fault fault_{Fault::None};
};

// Keep the hardware, compensation and torque gate active during joint-space
// initialization. Task controllers capture their own reference only at handoff.
class ImpedanceControllerBase
  : public friction_compensation_controller::FrictionCompensationController
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(
    const rclcpp::Time &, const rclcpp::Duration &) final;

protected:
  virtual controller_interface::return_type update_task(
    const rclcpp::Time &, const rclcpp::Duration &) = 0;
  bool accepting_targets() const {return motor_ready_.load() && initialized_.load();}

private:
  using StartupPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>;
  std::unique_ptr<StartupPublisher> startup_publisher_;
  double publish_elapsed_{0.};
  InitialMotion motion_;
  std::atomic<bool> initialized_{false};
};
}  // namespace omy_impedance
#endif  // OPEN_MANIPULATOR_IMPEDANCE_CONTROLLER__IMPEDANCE_CONTROLLER_BASE_HPP_
