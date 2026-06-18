#ifndef RASCL_HARDWARE_INTERFACE__RASCL_HARDWARE_INTERFACE_HPP_
#define RASCL_HARDWARE_INTERFACE__RASCL_HARDWARE_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace rascl_hardware_interface
{

class RASCLHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RASCLHardwareInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Parameters
  bool use_fake_hardware_;
  std::string adapter_;

  // State buffers
  std::vector<double> hw_position_states_;
  std::vector<double> hw_position_commands_;

  // Constants for encoder scaling (Faulhaber 3216 BX4 + 196:1 gear, and 2232 BX4 + 323:1 gear)
  std::vector<double> counts_per_rev_ = {3211264.0, 3211264.0, 3211264.0, 3876.0};

  // EtherCAT helper functions
  void write_controlword(uint16_t slave, uint16_t value);
  uint16_t read_statusword(uint16_t slave);
  uint32_t read_digital_inputs(uint16_t slave);
  int32_t read_actual_position(uint16_t slave);
};

}  // namespace rascl_hardware_interface

#endif  // RASCL_HARDWARE_INTERFACE__RASCL_HARDWARE_INTERFACE_HPP_
