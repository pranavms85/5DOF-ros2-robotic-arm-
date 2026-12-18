#include "arm_hardware_interface/arm_hardware_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <algorithm>
#include <cctype>

namespace arm_hardware_interface
{

hardware_interface::CallbackReturn ArmHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
    return hardware_interface::CallbackReturn::ERROR;

  hw_positions_.resize(info_.joints.size(), 0.0);
  hw_commands_.resize(info_.joints.size(), 0.0);
  cal_.resize(info_.joints.size());

  std::string i2c_bus = info_.hardware_parameters.count("i2c_bus")
    ? info_.hardware_parameters.at("i2c_bus") : "/dev/i2c-1";
  int address = info_.hardware_parameters.count("i2c_address")
    ? std::stoi(info_.hardware_parameters.at("i2c_address"), nullptr, 16) : 0x40;

  if (info_.hardware_parameters.count("debug_mode"))
  {
    std::string dm = info_.hardware_parameters.at("debug_mode");
    std::transform(dm.begin(), dm.end(), dm.begin(), ::tolower);
    debug_mode_ = (dm == "true" || dm == "1");
  }
  else
  {
    debug_mode_ = false;
  }

  pca_ = std::make_unique<PCA9685>(i2c_bus, static_cast<uint8_t>(address));

  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    const auto & joint = info_.joints[i];
    cal_[i].channel = static_cast<uint8_t>(std::stoi(joint.parameters.at("pca_channel")));
    cal_[i].min_us  = std::stod(joint.parameters.at("pulse_min_us"));
    cal_[i].max_us  = std::stod(joint.parameters.at("pulse_max_us"));
    cal_[i].min_rad = std::stod(joint.parameters.at("angle_min_rad"));
    cal_[i].max_rad = std::stod(joint.parameters.at("angle_max_rad"));
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
  if (debug_mode_)
  {
    RCLCPP_WARN(rclcpp::get_logger("ArmHardwareInterface"),
      "DEBUG MODE: skipping PCA9685 I2C init, will print commands to terminal instead");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  if (!pca_->open())
  {
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardwareInterface"), "Failed to open I2C device");
    return hardware_interface::CallbackReturn::ERROR;
  }
  pca_->setPWMFreq(50.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
  // On activate, snap commands to current positions (assume arm starts at 0 / home)
  for (size_t i = 0; i < hw_commands_.size(); ++i)
    hw_commands_[i] = hw_positions_[i];
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i)
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i)
    command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
  return command_interfaces;
}

hardware_interface::return_type ArmHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  // No position feedback from cheap servos - report last commanded position.
  // If you upgrade to servos with feedback (e.g. analog pot or smart serial servos), read real values here.
  hw_positions_ = hw_commands_;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  for (size_t i = 0; i < hw_commands_.size(); ++i)
  {
    const auto & c = cal_[i];
    double rad = std::clamp(hw_commands_[i], c.min_rad, c.max_rad);
    double t = (rad - c.min_rad) / (c.max_rad - c.min_rad);
    double pulse_us = c.min_us + t * (c.max_us - c.min_us);

    if (debug_mode_)
    {
      RCLCPP_INFO(rclcpp::get_logger("ArmHardwareInterface"),
        "joint[%zu] '%s': %.4f rad -> %.1f us (ch %d)",
        i, info_.joints[i].name.c_str(), rad, pulse_us, c.channel);
    }
    else
    {
      // Throttled log (every ~1s) alongside the real I2C write, so you can
      // confirm what's actually being sent to hardware without disabling it.
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger("ArmHardwareInterface"),
        clock_, 1000,
        "joint[%zu] '%s': %.4f rad -> %.1f us (ch %d) [LIVE]",
        i, info_.joints[i].name.c_str(), rad, pulse_us, c.channel);

      pca_->setServoPulseUs(c.channel, pulse_us);
    }
  }
  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware_interface

PLUGINLIB_EXPORT_CLASS(arm_hardware_interface::ArmHardwareInterface, hardware_interface::SystemInterface)
