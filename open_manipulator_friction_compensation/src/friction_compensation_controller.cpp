// Copyright 2021 ros2_control development team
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

// Modified for OMY-F3M. A single per-arm friction table is shared by the five effort plugins.
#include <algorithm>
#include <chrono>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include <friction_compensation_controller/friction_compensation_controller.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <controller_interface/helpers.hpp>

namespace friction_compensation_controller
{
namespace
{
int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

// The async hardware thread briefly owns the command handle during readout.
// Retry only a failed lock acquisition, with one shared budget for all axes.
bool write_effort(
  hardware_interface::LoanedCommandInterface & handle, double value, int64_t & deadline)
{
  if (handle.set_value(value)) {
    return true;
  }
  if (!deadline) {
    deadline = steady_now_ns() + 50000;  // 50 us out of a 2500 us controller cycle.
  }
  for (int retry = 0; retry < 64 && steady_now_ns() < deadline; ++retry) {
    if (handle.set_value(value, 1)) {
      return true;
    }
  }
  return false;
}

bool fresh_update(int64_t stamp)
{
  const auto age = steady_now_ns() - stamp;
  return stamp > 0 && age >= 0 && age < 50000000;
}
}  // namespace

FrictionCompensationController::FrictionCompensationController() = default;

controller_interface::InterfaceConfiguration
FrictionCompensationController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint_name : joint_names_) {
    for (const auto & interface_type : command_interface_types_) {
      config.names.push_back(joint_name + "/" + interface_type);
    }
  }

  return config;
}

controller_interface::InterfaceConfiguration
FrictionCompensationController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint_name : joint_names_) {
    for (const auto & interface_type : state_interface_types_) {
      config.names.push_back(joint_name + "/" + interface_type);
    }
  }

  return config;
}

controller_interface::return_type FrictionCompensationController::update(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const bool ready = motor_ready_.load();
  const double dt = period.seconds();
  if (!std::isfinite(dt) || dt <= 0.) {
    return controller_interface::return_type::ERROR;
  }
  if (!ready || !friction_compensation_enabled()) {
    friction_enabled_.store(false);
  }
  PositionVelocityObserver::Position positions{};
  for (size_t i = 0; i < n_joints_; ++i) {
    const auto position = joint_state_interface_[0][i].get().get_optional();
    const auto velocity = joint_state_interface_[1][i].get().get_optional();
    if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity)) {
      return controller_interface::return_type::ERROR;
    }
    positions[i] = joint_positions_[i] = *position;
    joint_velocities_[i] = *velocity;
    const unsigned int k = axis_[i];
    q_(k) = *position;
    q_dot_(k) = *velocity * params_.input_velocity_scaling_factors[i];
    q_ddot_(k) = first_update_ ? 0. :
      (q_dot_(k) - previous_velocities_[i]) *
      params_.input_acceleration_scaling_factors[i] / dt;
    previous_velocities_[i] = q_dot_(k);
  }
  first_update_ = false;

  const auto motion = position_velocity_observer_.update(time.seconds(), positions);
  if (dt > .02 || (!motion.valid && motion.status != PositionVelocityObserver::Status::Warming)) {
    friction_fault_.store(true);
    friction_fault_reason_.fetch_or(dt > .02 ? 1U : 2U);
    friction_enabled_.store(false);
    automatic_enable_pending_.store(false);
  }
  const bool at_rest = friction_reset_interlock_.update(
      positions, motion.velocity, dt, motion.valid, !friction_enabled_.load());
  friction_reset_ready_.store(at_rest);
  friction_last_update_ns_.store(steady_now_ns());
  // Only the update thread clears faults. Recheck rest after the service call.
  if (friction_reset_pending_.load()) {
    const bool allowed = at_rest && !friction_enabled_.load();
    if (allowed) {
      friction_fault_.store(false);
      friction_fault_reason_.store(0);
      automatic_enable_pending_.store(false);
    }
    friction_reset_succeeded_.store(allowed);
    friction_reset_completed_.store(friction_reset_requested_.load());
    friction_reset_pending_.store(false);
  }
  if (ready && at_rest && friction_compensation_enabled() && !friction_fault_.load() &&
    automatic_enable_pending_.exchange(false))
  {
    friction_enabled_.store(true);
  }
  const bool assist =
    ready && motion.valid && friction_enabled_.load() && !friction_fault_.load();
  static constexpr std::array<double, 6> amplitudes = {{2.4, 1.4, 1.4, 2.4, 1.4, 1.4}};
  static constexpr std::array<double, 6> frequencies = {{10., 5., 5., 10., 10., 10.}};
  const bool dither_enabled = params_.dither_enabled && assist && allow_dither();
  task_command_nm_ = external_effort_gate_.consume(
      *external_effort_buffer_.readFromRT(), steady_now_ns(), period.nanoseconds(), ready);
  if (solver_->CartToJnt(q_, q_dot_, q_ddot_, {}, torques_) < 0 ||
    solver_->CartToJnt(q_, stationary_, stationary_, {}, gravity_) < 0)
  {
    return controller_interface::return_type::ERROR;
  }

  const bool collision = *collision_flag_buffer_.readFromRT() && has_follower_data_.load();
  const auto * follower = collision ? follower_joint_positions_buffer_.readFromRT() : nullptr;
  for (size_t i = 0; i < n_joints_; ++i) {
    const auto k = axis_[i];
    const double scale = params_.torque_scaling_factors[i];
    const double gravity = gravity_(k) * scale;
    double baseline = torques_(k) * scale;
    if (!gravity_compensation_enabled()) {
      baseline -= gravity;
    }
    if (follower) {
      baseline += (i < 3 ? 6. : 1.) * ((*follower)[i] - positions[i]) * scale;
    }
    baseline_command_nm_[i] = baseline;
    if (!std::isfinite(baseline) || !std::isfinite(gravity)) {
      return controller_interface::return_type::ERROR;
    }
    const double velocity = motion.valid ? motion.velocity[i] : 0.;
    magnitudes_[i] = tables_[i].magnitude(positions[i], velocity, gravity);
    // Table entries already use the joint effort interface convention.
    dither_command_nm_[i] = dither_[i].update(
      amplitudes[i], frequencies[i], velocity, dt, dither_enabled);
    const double sliding = assistance_[i].update(
      magnitudes_[i], tables_[i].fraction, velocity, motion.recent_displacement[i], dt, assist);
    friction_command_nm_[i] = sliding + dither_command_nm_[i];
    actual_commands_[i] = baseline + friction_command_nm_[i] + task_command_nm_[i];
    if (!std::isfinite(actual_commands_[i])) {
      return controller_interface::return_type::ERROR;
    }
  }
  int64_t deadline = 0;
  for (size_t i = 0; i < n_joints_; ++i) {
    if (!write_effort(joint_command_interface_[0][i].get(), actual_commands_[i], deadline)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Effort command write failed on J%zu", i + 1);
      return controller_interface::return_type::ERROR;
    }
  }

  motor_ready_applied_.store(ready);
  friction_publish_elapsed_ += dt;
  if (friction_publish_elapsed_ >= .02 && friction_diagnostics_publisher_->trylock()) {
    auto & message = friction_diagnostics_publisher_->msg_;
    message.header.stamp = time;
    for (size_t i = 0; i < n_joints_; ++i) {
      auto & values = message.interface_values[i].values;
      values[0] = joint_positions_[i];
      values[1] = joint_velocities_[i];
      values[2] = motion.velocity[i];
      values[3] = motion.age;
      values[4] = motion.valid ? 1. : 0.;
      values[5] = magnitudes_[i];
      values[6] = friction_command_nm_[i];
      values[7] = baseline_command_nm_[i];
      values[8] = actual_commands_[i];
      values[9] = dt;
      values[10] = assist ? 1. : 0.;
      values[11] = friction_fault_reason_.load();
      values[12] = ready ? 1. : 0.;
      values[13] = dither_command_nm_[i];
    }
    friction_diagnostics_publisher_->unlockAndPublish();
    friction_publish_elapsed_ = 0.;
  }
  command_publish_elapsed_ += dt;
  if (command_publish_elapsed_ >= .01 && command_state_publisher_ &&
    command_state_publisher_->trylock())
  {
    auto & message = command_state_publisher_->msg_;
    message.header.stamp = time;
    for (size_t i = 0; i < n_joints_; ++i) {
      message.position[i] = joint_positions_[i];
      message.velocity[i] = joint_velocities_[i];
      message.effort[i] = actual_commands_[i];
    }
    command_state_publisher_->unlockAndPublish();
    command_publish_elapsed_ = 0.;
  }
  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn FrictionCompensationController::on_init()
{
  try {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    for (size_t i = 0; i < tables_.size(); ++i) {
      const auto prefix = "friction.joint" + std::to_string(i + 1) + ".";
      const auto array = [&](const std::string & key)
        {return get_node()->declare_parameter<std::vector<double>>(prefix + key, {}, fixed);};
      auto & table = tables_[i];
      table.speeds = array("speeds_rad_s");
      table.gravity = array("gravity_nm");
      table.positive = {array("positive.table_nm"), array("positive.ripple_nm")};
      table.negative = {array("negative.table_nm"), array("negative.ripple_nm")};
      table.fraction = get_node()->declare_parameter<double>(prefix + "fraction", -1., fixed);
      table.validate();
    }
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrictionCompensationController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();

  if (!param_listener_) {
    RCLCPP_ERROR(logger, "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }

  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();

  joint_names_ = params_.joints;
  n_joints_ = joint_names_.size();
  const auto valid = [](const auto & v)
    {
      return v.size() == 6 &&
             std::all_of(v.begin(), v.end(), [](double x) {return std::isfinite(x);});
    };
  if (n_joints_ != 6 || params_.command_interfaces != command_interface_types_ ||
    (!params_.command_joints.empty() && params_.command_joints != joint_names_) ||
    params_.state_interfaces != state_interface_types_ ||
    !valid(params_.input_velocity_scaling_factors) ||
    !valid(params_.input_acceleration_scaling_factors) ||
    !valid(params_.torque_scaling_factors) ||
    !kdl_parser::treeFromString(get_robot_description(), tree_))
  {
    RCLCPP_ERROR(logger, "Invalid OMY-F3M interfaces, scaling or URDF");
    return CallbackReturn::ERROR;
  }
  const auto & segments = tree_.getSegments();
  for (size_t i = 0; i < n_joints_; ++i) {
    auto segment = std::find_if(
        segments.begin(), segments.end(),
      [&](const auto & entry)
      {
        return GetTreeElementSegment(entry.second).getJoint().getName() == joint_names_[i];
        });
    if (joint_names_[i] != "joint" + std::to_string(i + 1) || segment == segments.end() ||
      GetTreeElementSegment(segment->second).getJoint().getType() == KDL::Joint::None)
    {
      RCLCPP_ERROR(logger, "Missing or unordered arm joint %zu", i + 1);
      return CallbackReturn::ERROR;
    }
    axis_[i] = GetTreeElementQNr(segment->second);
  }
  solver_ = std::make_unique<KDL::TreeIdSolver_RNE>(tree_, KDL::Vector(0., 0., -9.81));
  for (auto * array : {&q_, &q_dot_, &q_ddot_, &torques_, &stationary_, &gravity_}) {
    array->resize(tree_.getNrOfJoints());
    KDL::SetToZero(*array);
  }
  joint_command_interface_.resize(command_interface_types_.size());
  joint_state_interface_.resize(state_interface_types_.size());
  actual_commands_.assign(n_joints_, 0.);
  external_effort_buffer_.writeFromNonRT(EffortReference{});
  auto command_publisher = get_node()->create_publisher<sensor_msgs::msg::JointState>(
      "~/command_state", rclcpp::SensorDataQoS());
  command_state_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
          command_publisher);
  command_state_publisher_->msg_.name = joint_names_;
  command_state_publisher_->msg_.position.resize(n_joints_);
  command_state_publisher_->msg_.velocity.resize(n_joints_);
  command_state_publisher_->msg_.effort.resize(n_joints_);
  effort_subscription_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/commands", rclcpp::QoS(1),
    [this](const std_msgs::msg::Float64MultiArray::SharedPtr message)
    {
      if (!motor_ready_.load() || !controller_active_.load()) {
        return;
      }
      if (message->data.size() != 6) {
        external_effort_buffer_.writeFromNonRT(EffortReference{});
        RCLCPP_WARN(get_node()->get_logger(),
                      "Ignoring effort command: expected six Nm values");
        return;
      }
      EffortReference reference;
      std::copy_n(message->data.begin(), 6, reference.values.begin());
      reference.stamp_ns = steady_now_ns();
      if (!valid_effort_reference(reference)) {
        external_effort_buffer_.writeFromNonRT(EffortReference{});
        RCLCPP_WARN(get_node()->get_logger(), "Ignoring non-finite effort command");
        return;
      }
      reference.sequence = external_effort_sequence_.fetch_add(1) + 1;
      external_effort_buffer_.writeFromNonRT(reference);
      });
  effort_gate_service_ = get_node()->create_service<std_srvs::srv::SetBool>(
      "~/accept_external_effort",
    [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
      external_effort_buffer_.writeFromNonRT(EffortReference{});
      motor_ready_.store(request->data);
      automatic_enable_pending_.store(request->data && friction_compensation_enabled());
      if (!request->data) {
        friction_enabled_.store(false);
      }
      response->success = true;
      response->message =
      request->data ?
      "Motor ready: external effort accepted; friction starts with a valid observer" :
      "External effort and friction disabled; gravity remains active";
      });
  collision_flag_buffer_.writeFromNonRT(false);
  joint_positions_.resize(n_joints_);
  joint_velocities_.resize(n_joints_);
  previous_velocities_.resize(n_joints_);  // Initialize previous velocities vector
  has_follower_data_.store(false);
  follower_joint_state_sub_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState::SharedPtr msg)
    {
      if (msg->name.size() != msg->position.size()) {
        return;
      }
      std::array<double, 6> follower{};
      for (size_t i = 0; i < follower.size(); ++i) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
        if (it == msg->name.end()) {
          return;
        }
        follower[i] = msg->position[std::distance(msg->name.begin(), it)];
        if (!std::isfinite(follower[i])) {
          return;
        }
      }
      follower_joint_positions_buffer_.writeFromNonRT(follower);
      has_follower_data_.store(true);
      });

  collision_flag_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
      "/collision_flag", rclcpp::QoS(10), [this](const std_msgs::msg::Bool::SharedPtr msg)
    {collision_flag_buffer_.writeFromNonRT(msg->data);});

  friction_enabled_.store(false);
  auto publisher = get_node()->create_publisher<control_msgs::msg::DynamicJointState>(
      "~/friction_diagnostics", rclcpp::SensorDataQoS());
  friction_diagnostics_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<control_msgs::msg::DynamicJointState>>(
          publisher);
  auto & diagnostics = friction_diagnostics_publisher_->msg_;
  diagnostics.joint_names = joint_names_;
  diagnostics.interface_values.resize(n_joints_);
  for (auto & entry : diagnostics.interface_values) {
    entry.interface_names = {"position",
      "velocity",
      "position_velocity_rad_s",
      "position_velocity_age_s",
      "position_velocity_valid",
      "model_magnitude_nm",
      "assistance_nm",
      "baseline_nm",
      "total_command_nm",
      "period_s",
      "friction_enabled",
      "fault_reason",
      "enabled",
      "dither_nm"};
    entry.values.resize(entry.interface_names.size());
  }
  friction_switch_ = get_node()->create_service<std_srvs::srv::SetBool>(
      "~/set_friction_enabled",
    [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
      if (request->data && !friction_compensation_enabled()) {
        response->success = false;
        response->message =
        "Friction disabled by controller YAML; change configuration and restart launch";
        return;
      }
      if (request->data && friction_fault_.load()) {
        response->success = false;
        response->message =
        "Assistance fault latched. Hold still with assistance OFF, then "
        "reset_friction_fault";
        return;
      }
      if (request->data &&
      (friction_reset_pending_.load() || !fresh_update(friction_last_update_ns_.load()) ||
      (!friction_enabled_.load() && !friction_reset_ready_.load())))
      {
        response->success = false;
        response->message =
        "Hold all joints still with assistance OFF for 0.5 s; no reset may be pending";
        return;
      }
      response->success =
      controller_active_.load() && (!request->data || motor_ready_.load());
      response->message = response->success ? "Assistance toggled; gravity unchanged" :
      "Wait for active controller and motor readback";
      if (response->success) {
        automatic_enable_pending_.store(false);
        friction_enabled_.store(request->data);
      }
      });
  friction_reset_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/reset_friction_fault",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
      response->success = controller_active_.load() && !friction_enabled_.load() &&
      !friction_reset_pending_.load() && friction_reset_ready_.load() &&
      fresh_update(friction_last_update_ns_.load());
      if (!response->success) {
        response->message =
        "Reset rejected: need active controller, assistance OFF, fresh state and 0.5 s "
        "rest";
        return;
      }
      const auto request_id = friction_reset_requested_.fetch_add(1) + 1;
      friction_reset_succeeded_.store(false);
      friction_reset_pending_.store(true);
      response->message = "Reset queued (request " + std::to_string(request_id) +
      "); check reset_completed/reset_succeeded. Assistance remains OFF; "
      "gravity unchanged";
      });
  friction_status_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/get_friction_status",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
      response->success = true;
      std::ostringstream status;
      status   << std::boolalpha << "{\"active\":" << controller_active_.load()
               << ",\"configured\":" << true << ",\"enabled\":" << friction_enabled_.load()
               << ",\"motor_ready_applied\":" << motor_ready_applied_.load()
               << ",\"fault\":" << friction_fault_.load()
               << ",\"fault_reason_code\":" << friction_fault_reason_.load()
               << ",\"reset_ready\":"
               << (friction_reset_ready_.load() &&
      fresh_update(friction_last_update_ns_.load()))
               << ",\"reset_pending\":" << friction_reset_pending_.load()
               << ",\"reset_requested\":" << friction_reset_requested_.load()
               << ",\"reset_completed\":" << friction_reset_completed_.load()
               << ",\"reset_succeeded\":" << friction_reset_succeeded_.load() << "}";
      response->message = status.str();
      });

  RCLCPP_INFO(get_node()->get_logger(),
              "FrictionCompensationController configured successfully.");
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrictionCompensationController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();

  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();
  // order all joints in the storage
  // get_ordered_interfaces appends references. Previous activation's loans
  // have been released by controller_manager and must not be retained.
  for (auto & interfaces : joint_command_interface_) {
    interfaces.clear();
  }
  for (auto & interfaces : joint_state_interface_) {
    interfaces.clear();
  }
  for (const auto & interface : params_.command_interfaces) {
    auto it =
      std::find(command_interface_types_.begin(), command_interface_types_.end(), interface);
    auto index = static_cast<size_t>(std::distance(command_interface_types_.begin(), it));
    if (!controller_interface::get_ordered_interfaces(
            command_interfaces_, joint_names_, interface, joint_command_interface_[index]))
    {
      RCLCPP_ERROR(logger, "Expected %zu '%s' command interfaces, got %zu.", n_joints_,
                   interface.c_str(), joint_command_interface_[index].size());
      return CallbackReturn::ERROR;
    }
  }
  for (const auto & interface : params_.state_interfaces) {
    auto it =
      std::find(state_interface_types_.begin(), state_interface_types_.end(), interface);
    auto index = static_cast<size_t>(std::distance(state_interface_types_.begin(), it));
    if (!controller_interface::get_ordered_interfaces(state_interfaces_, params_.joints,
                                                      interface, joint_state_interface_[index]))
    {
      RCLCPP_ERROR(logger, "Expected %zu '%s' state interfaces, got %zu.", n_joints_,
                   interface.c_str(), joint_state_interface_[index].size());
      return CallbackReturn::ERROR;
    }
  }
  first_update_ = true;
  external_effort_buffer_.writeFromNonRT(EffortReference{});
  motor_ready_.store(!params_.require_motor_ready);
  motor_ready_applied_.store(false);
  automatic_enable_pending_.store(!params_.require_motor_ready &&
                                  friction_compensation_enabled());
  command_publish_elapsed_ = 0.;
  position_velocity_observer_.reset();
  friction_fault_.store(false);
  friction_fault_reason_.store(0);
  friction_reset_interlock_.reset();
  friction_reset_ready_.store(false);
  friction_reset_pending_.store(false);
  friction_reset_requested_.store(0);
  friction_reset_completed_.store(0);
  friction_reset_succeeded_.store(false);
  friction_last_update_ns_.store(0);
  friction_enabled_.store(false);
  for (auto & friction : assistance_) {
    friction.reset();
  }
  for (auto & waveform : dither_) {
    waveform.reset();
  }
  friction_publish_elapsed_ = 0.;
  controller_active_.store(true);
  RCLCPP_INFO(get_node()->get_logger(),
              "FrictionCompensationController activated successfully.");
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrictionCompensationController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  controller_active_.store(false);
  int64_t deadline = 0;
  for (size_t i = 0; i < n_joints_; ++i) {
    for (size_t j = 0; j < command_interface_types_.size(); ++j) {
      auto & handle = command_interfaces_[i * command_interface_types_.size() + j];
      if (!write_effort(handle, 0., deadline)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to reset command value for joint %zu, interface %zu", i, j);
      }
    }
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "FrictionCompensationController deactivated successfully.");
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrictionCompensationController::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Reset flags and parameters
  motor_ready_.store(false);
  controller_active_.store(false);
  friction_diagnostics_publisher_.reset();

  // Clear KDL tree and joint name map
  tree_ = KDL::Tree();

  solver_.reset();

  RCLCPP_INFO(get_node()->get_logger(),
              "FrictionCompensationController cleaned up successfully.");
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FrictionCompensationController::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  controller_active_.store(false);
  RCLCPP_ERROR(get_node()->get_logger(), "Error occurred in FrictionCompensationController.");
  return CallbackReturn::ERROR;
}

controller_interface::CallbackReturn FrictionCompensationController::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  controller_active_.store(false);
  RCLCPP_INFO(get_node()->get_logger(), "Shutting down FrictionCompensationController.");
  return CallbackReturn::SUCCESS;
}

}  // namespace friction_compensation_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(friction_compensation_controller::FrictionCompensationController,
                       controller_interface::ControllerInterface)
