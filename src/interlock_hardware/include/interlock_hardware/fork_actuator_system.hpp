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

#ifndef INTERLOCK_HARDWARE__FORK_ACTUATOR_SYSTEM_HPP_
#define INTERLOCK_HARDWARE__FORK_ACTUATOR_SYSTEM_HPP_

#include <atomic>
#include <map>
#include <memory>
#include <string>

#include "gz_ros2_control/gz_system_interface.hpp"
#include "interlock_hardware/fork_motion.hpp"

namespace interlock_hardware
{

/// ros2_control system for the one-joint fork lift.
/// Command interface: position. State interfaces: position, velocity, and effort, which is
/// the force the lift is holding up and so works as a load cell.
class ForkActuatorSystem : public gz_ros2_control::GazeboSimSystemInterface
{
public:
  // Called by gz_ros2_control before on_init.
  bool initSim(
    rclcpp::Node::SharedPtr & model_nh,
    std::map<std::string, gz::sim::Entity> & joints,
    const hardware_interface::HardwareInfo & hardware_info,
    gz::sim::EntityComponentManager & ecm,
    unsigned int update_rate) override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  gz::sim::EntityComponentManager * ecm_{nullptr};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
  std::string position_name_;
  std::string velocity_name_;
  std::string effort_name_;
  std::unique_ptr<ForkMotion> motion_;
  // Lifecycle callbacks run on an executor thread, write() on the simulator thread.
  std::atomic<bool> active_{false};
  std::atomic<bool> restart_{true};
  double position_;
  rclcpp::Time last_write_{0, 0, RCL_ROS_TIME};
};

}  // namespace interlock_hardware

#endif  // INTERLOCK_HARDWARE__FORK_ACTUATOR_SYSTEM_HPP_
