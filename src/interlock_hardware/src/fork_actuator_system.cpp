// Copyright (c) 2026 Muddassir Lateef
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "interlock_hardware/fork_actuator_system.hpp"

#include <exception>
#include <limits>
#include <map>
#include <memory>
#include <string>

#include "gz/sim/components/JointPosition.hh"
#include "gz/sim/components/JointTransmittedWrench.hh"
#include "gz/sim/components/JointVelocity.hh"
#include "gz/sim/components/JointVelocityCmd.hh"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace interlock_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
namespace components = gz::sim::components;

bool ForkActuatorSystem::initSim(
  rclcpp::Node::SharedPtr & model_nh,
  std::map<std::string, gz::sim::Entity> & joints,
  const hardware_interface::HardwareInfo & hardware_info,
  gz::sim::EntityComponentManager & ecm,
  unsigned int /*update_rate*/)
{
  nh_ = model_nh;
  ecm_ = &ecm;
  position_ = std::numeric_limits<double>::quiet_NaN();
  if (hardware_info.joints.size() != 1) {
    RCLCPP_ERROR(nh_->get_logger(), "Fork actuator needs exactly one joint");
    return false;
  }
  const auto it = joints.find(hardware_info.joints[0].name);
  if (it == joints.end()) {
    RCLCPP_ERROR(
      nh_->get_logger(), "Fork joint '%s' is not in the simulated model",
      hardware_info.joints[0].name.c_str());
    return false;
  }
  joint_ = it->second;
  // The physics system only reports joint state for joints that carry these components.
  if (!ecm_->EntityHasComponentType(joint_, components::JointPosition::typeId)) {
    ecm_->CreateComponent(joint_, components::JointPosition());
  }
  if (!ecm_->EntityHasComponentType(joint_, components::JointVelocity::typeId)) {
    ecm_->CreateComponent(joint_, components::JointVelocity());
  }
  if (!ecm_->EntityHasComponentType(joint_, components::JointTransmittedWrench::typeId)) {
    ecm_->CreateComponent(joint_, components::JointTransmittedWrench());
  }
  return true;
}

CallbackReturn ForkActuatorSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & joint = info_.joints[0];
  if (joint.command_interfaces.size() != 1 ||
    joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
    joint.state_interfaces.size() != 3)
  {
    RCLCPP_ERROR(
      get_logger(), "Fork joint needs a position command and position, velocity and effort states");
    return CallbackReturn::ERROR;
  }
  position_name_ = joint.name + "/" + hardware_interface::HW_IF_POSITION;
  velocity_name_ = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
  effort_name_ = joint.name + "/" + hardware_interface::HW_IF_EFFORT;
  try {
    const auto parameter = [this](const std::string & name) {
        return std::stod(info_.hardware_parameters.at(name));
      };
    motion_ = std::make_unique<ForkMotion>(
      ForkLimits{
        parameter("min_position"), parameter("max_position"),
        parameter("max_velocity"), parameter("max_acceleration")});
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Invalid fork limits: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn ForkActuatorSystem::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  restart_ = true;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn ForkActuatorSystem::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  return CallbackReturn::SUCCESS;
}

return_type ForkActuatorSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const auto * position = ecm_->Component<components::JointPosition>(joint_);
  const auto * velocity = ecm_->Component<components::JointVelocity>(joint_);
  // Empty until the first physics step.
  if (position && !position->Data().empty() && velocity && !velocity->Data().empty()) {
    position_ = position->Data()[0];
    set_state(position_name_, position_);
    set_state(velocity_name_, velocity->Data()[0]);
  }
  const auto * wrench = ecm_->Component<components::JointTransmittedWrench>(joint_);
  if (wrench) {
    // The lift axis is vertical, so the vertical force is what the actuator supports.
    set_state(effort_name_, wrench->Data().force().z());
  }
  return return_type::OK;
}

return_type ForkActuatorSystem::write(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  // gz_ros2_control calls this every simulation step, which is more often than the
  // controller period it passes in, so the elapsed time is measured here. The time is
  // occasionally repeated from the previous step, which gives a dt of zero.
  const double dt = last_write_.nanoseconds() == 0 ? 0.0 : (time - last_write_).seconds();
  last_write_ = time;

  double velocity = 0.0;
  if (active_) {
    if (restart_.exchange(false)) {
      motion_->reset(position_, get_command(position_name_));
    }
    motion_->set_target(get_command(position_name_));
    velocity = motion_->update(position_, dt);
  }
  ecm_->SetComponentData<components::JointVelocityCmd>(joint_, {velocity});
  return return_type::OK;
}

}  // namespace interlock_hardware

PLUGINLIB_EXPORT_CLASS(
  interlock_hardware::ForkActuatorSystem, gz_ros2_control::GazeboSimSystemInterface)
