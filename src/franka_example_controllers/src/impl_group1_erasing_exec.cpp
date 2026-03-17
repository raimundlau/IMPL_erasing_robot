// Copyright (c) 2023 Franka Robotics GmbH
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

#include <franka_example_controllers/impl_group1_erasing_exec.hpp>
#include <franka_example_controllers/robot_utils.hpp>

#include <cassert>
#include <cmath>
#include <exception>
#include <string>
#include <fstream>
#include <sstream>

#include <Eigen/Eigen>

namespace franka_example_controllers {

controller_interface::InterfaceConfiguration
JointImpedanceErasingControllerExec::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointImpedanceErasingControllerExec::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

controller_interface::return_type JointImpedanceErasingControllerExec::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& period) {
  updateJointStates();
  elapsed_time_ = elapsed_time_ + period.seconds();

  // Get target position from trajectory based on elapsed time
  Vector7d q_goal = getTargetPosition(elapsed_time_);

  const double kAlpha = 0.99;
  dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
  Vector7d tau_d_calculated =
      k_gains_.cwiseProduct(q_goal - q_) + d_gains_.cwiseProduct(-dq_filtered_);
  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(tau_d_calculated(i));
  }
  return controller_interface::return_type::OK;
}

CallbackReturn JointImpedanceErasingControllerExec::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointImpedanceErasingControllerExec::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  if (k_gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_gains parameter not set");
    return CallbackReturn::FAILURE;
  }
  if (k_gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_gains should be of size %d but is of size %ld",
                 num_joints, k_gains.size());
    return CallbackReturn::FAILURE;
  }
  if (d_gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "d_gains parameter not set");
    return CallbackReturn::FAILURE;
  }
  if (d_gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "d_gains should be of size %d but is of size %ld",
                 num_joints, d_gains.size());
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < num_joints; ++i) {
    d_gains_(i) = d_gains.at(i);
    k_gains_(i) = k_gains.at(i);
  }
  dq_filtered_.setZero();

  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  arm_id_ = robot_utils::getRobotNameFromDescription(robot_description_, get_node()->get_logger());

  return CallbackReturn::SUCCESS;
}

CallbackReturn JointImpedanceErasingControllerExec::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  updateJointStates();
  dq_filtered_.setZero();
  initial_q_ = q_;
  elapsed_time_ = 0.0;
  current_trajectory_index_ = 0;

  // Load trajectory from file
  if (!loadTrajectory("/home/impl-user/franka_ros2_ws/joints_recording.txt")) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to load trajectory file");
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(get_node()->get_logger(), "Loaded %zu trajectory points", trajectory_.size());

  return CallbackReturn::SUCCESS;
}

void JointImpedanceErasingControllerExec::updateJointStates() {
  for (auto i = 0; i < num_joints; ++i) {
    const auto& position_interface = state_interfaces_.at(2 * i);
    const auto& velocity_interface = state_interfaces_.at(2 * i + 1);

    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");

    q_(i) = position_interface.get_value();
    dq_(i) = velocity_interface.get_value();
  }
}

bool JointImpedanceErasingControllerExec::loadTrajectory(const std::string& filename) {
  std::ifstream file(filename);
  if (!file.is_open()) {
    return false;
  }

  trajectory_.clear();
  std::string line;
  while (std::getline(file, line)) {
    std::stringstream ss(line);
    TrajectoryPoint point;
    std::string value;
    
    // Read time
    if (!std::getline(ss, value, ',')) continue;
    point.time = std::stod(value);
    
    // Read 7 joint positions
    for (int i = 0; i < num_joints; ++i) {
      if (!std::getline(ss, value, ',')) {
        return false;
      }
      point.joint_positions(i) = std::stod(value);
    }
    
    trajectory_.push_back(point);
  }
  
  file.close();
  return !trajectory_.empty();
}

JointImpedanceErasingControllerExec::Vector7d 
JointImpedanceErasingControllerExec::getTargetPosition(double time) {
  // If trajectory is empty, return initial position
  if (trajectory_.empty()) {
    return initial_q_;
  }
  
  // If time is before first point, return first position
  if (time <= trajectory_[0].time) {
    return trajectory_[0].joint_positions;
  }
  
  // If time is after last point, return last position
  if (time >= trajectory_.back().time) {
    return trajectory_.back().joint_positions;
  }
  
  // Find the appropriate trajectory segment
  // Start from current index for efficiency
  while (current_trajectory_index_ < trajectory_.size() - 1 && 
         trajectory_[current_trajectory_index_ + 1].time <= time) {
    current_trajectory_index_++;
  }
  
  // Interpolate between current and next point
  size_t idx1 = current_trajectory_index_;
  size_t idx2 = idx1 + 1;
  
  if (idx2 >= trajectory_.size()) {
    return trajectory_[idx1].joint_positions;
  }
  
  double t1 = trajectory_[idx1].time;
  double t2 = trajectory_[idx2].time;
  double alpha = (time - t1) / (t2 - t1);
  
  // Linear interpolation
  return (1.0 - alpha) * trajectory_[idx1].joint_positions + 
         alpha * trajectory_[idx2].joint_positions;
}

}  // namespace franka_example_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_example_controllers::JointImpedanceErasingControllerExec,
                       controller_interface::ControllerInterface)
