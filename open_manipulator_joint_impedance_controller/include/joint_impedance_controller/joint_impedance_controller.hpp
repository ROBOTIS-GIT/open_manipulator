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

#ifndef JOINT_IMPEDANCE_CONTROLLER__JOINT_IMPEDANCE_CONTROLLER_HPP_
#define JOINT_IMPEDANCE_CONTROLLER__JOINT_IMPEDANCE_CONTROLLER_HPP_
#include <memory>
#include "friction_compensation_controller/friction_compensation_controller.hpp"
#include "joint_impedance_controller/impedance_law.hpp"

namespace omy_joint_impedance
{
// A distinct plugin: the original compensation plugin and launch are untouched.
// The base class owns compensation, hardware loans, readiness and brake services.
class JointImpedanceController
  : public friction_compensation_controller::FrictionCompensationController
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(
    const rclcpp::Time &,
    const rclcpp::Duration &) override;

private:
  bool gravity_compensation_enabled() const override {return gravity_compensation_enabled_;}
  bool friction_compensation_enabled() const override {return friction_compensation_enabled_;}
  bool gravity_compensation_enabled_{true};
  bool friction_compensation_enabled_{true};
  using Base = friction_compensation_controller::FrictionCompensationController;
  using EffortReference = friction_compensation_controller::EffortReference;
  ImpedanceLaw impedance_;
  Output output_;
  realtime_tools::RealtimeBuffer<EffortReference> input_;
  friction_compensation_controller::EffortReferenceGate input_gate_;
  std::atomic<uint64_t> input_sequence_{0};
  // Optional position targets. Without a publisher, activation-pose hold is unchanged.
  realtime_tools::RealtimeBuffer<EffortReference> position_input_;
  std::atomic<uint64_t> position_sequence_{0};
  uint64_t applied_position_sequence_{0};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr position_subscription_;
  std::unique_ptr<realtime_tools::RealtimePublisher<control_msgs::msg::DynamicJointState>>
  state_publisher_;
  double state_elapsed_{0.};
  uint64_t updates_{0};
};
}  // namespace omy_joint_impedance

#endif  // JOINT_IMPEDANCE_CONTROLLER__JOINT_IMPEDANCE_CONTROLLER_HPP_
