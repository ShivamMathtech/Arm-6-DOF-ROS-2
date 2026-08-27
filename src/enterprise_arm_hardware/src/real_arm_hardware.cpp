#include "enterprise_arm_hardware/real_arm_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace enterprise_arm_hardware
{

hardware_interface::CallbackReturn RealArmHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.size() != kArmJointCount) {
    RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"), "Expected six hardware joints");
    return hardware_interface::CallbackReturn::ERROR;
  }
  endpoint_ = info_.hardware_parameters.count("transport") ?
    info_.hardware_parameters.at("transport") : "unconfigured";
  allow_activation_ = info_.hardware_parameters.count("allow_activation") &&
    info_.hardware_parameters.at("allow_activation") == "true";
  for (std::size_t index = 0; index < kArmJointCount; ++index) {
    state_.position[index] = 0.0;
    command_.position[index] = 0.0;
    for (const auto & interface : info_.joints[index].state_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        const auto initial = interface.parameters.find("initial_value");
        if (initial != interface.parameters.end()) {
          try {
            state_.position[index] = std::stod(initial->second);
            command_.position[index] = state_.position[index];
          } catch (const std::exception &) {
            RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"),
              "Invalid initial_value for %s", info_.joints[index].name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
          }
        }
      }
    }
  }
  transport_ = std::make_unique<NullTransport>();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RealArmHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  if (!allow_activation_ || endpoint_ == "unconfigured") {
    RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"),
      "Real hardware is fail-closed. Install a vendor transport and explicitly enable activation.");
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::string error;
  if (!transport_->configure(endpoint_, error)) {
    RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"), "%s", error.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RealArmHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::string error;
  if (!transport_ || !transport_->activate(error) || transport_->emergencyStopActive()) {
    RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"),
      "Activation rejected: %s", error.empty() ? "E-stop active" : error.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_ = true;
  error_logged_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RealArmHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (transport_) {transport_->deactivate();}
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RealArmHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(kArmJointCount * 3);
  for (std::size_t index = 0; index < kArmJointCount; ++index) {
    interfaces.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_POSITION,
      &state_.position[index]);
    interfaces.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_VELOCITY,
      &state_.velocity[index]);
    interfaces.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_EFFORT,
      &state_.effort[index]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> RealArmHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t index = 0; index < kArmJointCount; ++index) {
    for (const auto & configured : info_.joints[index].command_interfaces) {
      if (configured.name == hardware_interface::HW_IF_POSITION) {
        interfaces.emplace_back(info_.joints[index].name, configured.name, &command_.position[index]);
      } else if (configured.name == hardware_interface::HW_IF_VELOCITY) {
        interfaces.emplace_back(info_.joints[index].name, configured.name, &command_.velocity[index]);
      } else if (configured.name == hardware_interface::HW_IF_EFFORT) {
        interfaces.emplace_back(info_.joints[index].name, configured.name, &command_.effort[index]);
      }
    }
  }
  return interfaces;
}

hardware_interface::return_type RealArmHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_ || !transport_) {return hardware_interface::return_type::ERROR;}
  std::string error;
  if (!transport_->read(state_, error) || !state_.communication_ok || state_.emergency_stop) {
    if (!error_logged_) {
      RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"),
        "Hardware read failed: %s", error.c_str());
      error_logged_ = true;
    }
    return hardware_interface::return_type::ERROR;
  }
  error_logged_ = false;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RealArmHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto finite = [](const JointArray & values) {
      return std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);});
    };
  if (!active_ || !transport_ || transport_->emergencyStopActive() ||
    !finite(command_.position) || !finite(command_.velocity) || !finite(command_.effort))
  {
    return hardware_interface::return_type::ERROR;
  }
  std::string error;
  if (!transport_->write(command_, error)) {
    if (!error_logged_) {
      RCLCPP_ERROR(rclcpp::get_logger("RealArmHardware"),
        "Hardware write failed: %s", error.c_str());
      error_logged_ = true;
    }
    return hardware_interface::return_type::ERROR;
  }
  error_logged_ = false;
  return hardware_interface::return_type::OK;
}

}  // namespace enterprise_arm_hardware

PLUGINLIB_EXPORT_CLASS(
  enterprise_arm_hardware::RealArmHardware, hardware_interface::SystemInterface)
