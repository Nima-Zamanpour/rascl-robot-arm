#include "rascl_hardware_interface/rascl_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include <soem/soem.h>

namespace rascl_hardware_interface
{

// SOEM buffer
char IOmap[4096];
ecx_contextt ecx_context;

hardware_interface::CallbackReturn RASCLHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_position_state_ = std::numeric_limits<double>::quiet_NaN();
  hw_position_command_ = std::numeric_limits<double>::quiet_NaN();

  // Parse parameters from URDF
  use_fake_hardware_ = (info_.hardware_parameters.at("use_fake_hardware") == "true");
  adapter_ = info_.hardware_parameters.at("adapter");

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RASCLHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_position_state_));

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RASCLHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(hardware_interface::CommandInterface(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_position_command_));

  return command_interfaces;
}

hardware_interface::CallbackReturn RASCLHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!use_fake_hardware_) {
    RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Initializing EtherCAT on %s", adapter_.c_str());
    if (ecx_init(&ecx_context, adapter_.c_str()) > 0) {
      if (ecx_config_init(&ecx_context) > 0) {
        RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "%d slaves found.", ecx_context.slavecount);
        ecx_config_map_group(&ecx_context, &IOmap, 0);
        ecx_configdc(&ecx_context);
        
        // Wait for all slaves to reach SAFE_OP state
        ecx_statecheck(&ecx_context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "No slaves found!");
        return hardware_interface::CallbackReturn::ERROR;
      }
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "No socket connection on %s", adapter_.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

void RASCLHardwareInterface::write_controlword(uint16_t value)
{
  ecx_SDOwrite(&ecx_context, 1, 0x6040, 0, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);
}

uint16_t RASCLHardwareInterface::read_statusword()
{
  uint16_t value = 0;
  int os = sizeof(value);
  ecx_SDOread(&ecx_context, 1, 0x6041, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
  return value;
}

int32_t RASCLHardwareInterface::read_actual_position()
{
  int32_t value = 0;
  int os = sizeof(value);
  ecx_SDOread(&ecx_context, 1, 0x6064, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
  return value;
}

hardware_interface::CallbackReturn RASCLHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!use_fake_hardware_) {
    // Request OP state
    ecx_context.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    ecx_writestate(&ecx_context, 0);

    // Wait for OP state
    ecx_statecheck(&ecx_context, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);

    if (ecx_context.slavelist[0].state != EC_STATE_OPERATIONAL) {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Not all slaves reached OP state.");
      return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Enabling CiA402 drive...");

    // Set Profile Position Mode (mode 1)
    int8_t mode = 1;
    ecx_SDOwrite(&ecx_context, 1, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTRXM);

    // Fault reset
    write_controlword(0x0080);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Shutdown
    write_controlword(0x0006);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Switch on
    write_controlword(0x0007);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Enable operation
    write_controlword(0x000F);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    uint16_t sw = read_statusword();
    if (!(sw & 0x04)) {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Drive not enabled! Statusword: 0x%04X", sw);
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Set command to current actual position initially
    hw_position_command_ = read_actual_position() / counts_per_rev_ * 2.0 * M_PI;
    hw_position_state_ = hw_position_command_;
  } else {
    // Set default values for fake hardware
    hw_position_state_ = 0.0;
    hw_position_command_ = 0.0;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RASCLHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!use_fake_hardware_) {
    // Shutdown drive
    write_controlword(0x0006);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RASCLHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!use_fake_hardware_) {
    ecx_close(&ecx_context);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RASCLHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!use_fake_hardware_) {
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);

    // Read via SDO for simplicity in this implementation (normally PDO is used)
    int32_t raw_pos = read_actual_position();
    hw_position_state_ = (raw_pos / counts_per_rev_) * 2.0 * M_PI;
  } else {
    hw_position_state_ = hw_position_command_;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RASCLHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!use_fake_hardware_) {
    int32_t target_counts = static_cast<int32_t>((hw_position_command_ / (2.0 * M_PI)) * counts_per_rev_);
    
    // Write target position (0x607A) via SDO
    ecx_SDOwrite(&ecx_context, 1, 0x607A, 0, FALSE, sizeof(target_counts), &target_counts, EC_TIMEOUTRXM);

    // Trigger new set-point
    write_controlword(0x001F);
    
    // Reset bit 4 (assume small enough loop time we don't block here, or ideally use PDO)
    write_controlword(0x000F);
  }

  return hardware_interface::return_type::OK;
}

}  // namespace rascl_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  rascl_hardware_interface::RASCLHardwareInterface, hardware_interface::SystemInterface)
