#pragma once
#include <vector>
#include <string>
#include <memory>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "arm_hardware_interface/pca9685.hpp"

namespace arm_hardware_interface
{

class ArmHardwareInterface : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  // if true, skip all I2C/PCA9685 calls and just log computed pulse widths -
  // lets this plugin run on a PC with no PCA9685 attached for debugging
  bool debug_mode_{false};

  // used for RCLCPP_INFO_THROTTLE in write() - SystemInterface has no get_clock()
  rclcpp::Clock clock_{RCL_ROS_TIME};

  // per-joint state
  std::vector<double> hw_positions_;      // radians, read back (=commanded, no real feedback)
  std::vector<double> hw_commands_;       // radians, from controller

  // calibration per joint, indexed same as joints
  struct ServoCal {
    uint8_t channel;
    double min_us;      // pulse width at joint min angle
    double max_us;      // pulse width at joint max angle
    double min_rad;      // joint angle lower limit
    double max_rad;      // joint angle upper limit
  };
  std::vector<ServoCal> cal_;

  std::unique_ptr<PCA9685> pca_;
};

}  // namespace arm_hardware_interface
