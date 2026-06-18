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

  hw_position_states_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_position_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

  // Parse parameters from URDF
  use_fake_hardware_ = (info_.hardware_parameters.at("use_fake_hardware") == "true");
  adapter_ = info_.hardware_parameters.at("adapter");

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RASCLHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_position_states_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RASCLHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_position_commands_[i]));
  }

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

void RASCLHardwareInterface::write_controlword(uint16_t slave, uint16_t value)
{
  ecx_SDOwrite(&ecx_context, slave, 0x6040, 0, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);
}

uint16_t RASCLHardwareInterface::read_statusword(uint16_t slave)
{
  uint16_t value = 0;
  int os = sizeof(value);
  ecx_SDOread(&ecx_context, slave, 0x6041, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
  return value;
}

uint32_t RASCLHardwareInterface::read_digital_inputs(uint16_t slave)
{
  uint32_t value = 0;
  int os = sizeof(value);
  ecx_SDOread(&ecx_context, slave, 0x60FD, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
  return value;
}

int32_t RASCLHardwareInterface::read_actual_position(uint16_t slave)
{
  int32_t value = 0;
  int os = sizeof(value);
  ecx_SDOread(&ecx_context, slave, 0x6064, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
  return value;
}

hardware_interface::CallbackReturn RASCLHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!use_fake_hardware_) {
    // Request OP state for all slaves
    for (int i = 1; i <= ecx_context.slavecount; i++) {
        ecx_context.slavelist[i].state = EC_STATE_OPERATIONAL;
    }
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    ecx_writestate(&ecx_context, 0);

    // Wait for OP state
    ecx_statecheck(&ecx_context, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);

    for (int i = 1; i <= ecx_context.slavecount; i++) {
        if (ecx_context.slavelist[i].state != EC_STATE_OPERATIONAL) {
          RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %d did not reach OP state.", i);
          return hardware_interface::CallbackReturn::ERROR;
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Enabling CiA402 drives...");

    // Set Profile Position Mode (mode 1) and enable each drive
    for (size_t j = 0; j < info_.joints.size(); ++j) {
        uint16_t slave = j + 1; // Slaves are 1-indexed

        // Read existing Homing Method (0x6098)
        int8_t homing_method = 0;
        int os_method = sizeof(homing_method);
        ecx_SDOread(&ecx_context, slave, 0x6098, 0, FALSE, &os_method, &homing_method, EC_TIMEOUTRXM);

        // Read Homing Speed during search for switch (0x6099:01)
        uint32_t speed_switch = 0;
        int os_speed = sizeof(speed_switch);
        ecx_SDOread(&ecx_context, slave, 0x6099, 1, FALSE, &os_speed, &speed_switch, EC_TIMEOUTRXM);

        RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), 
                    "Slave %d Factory Homing Setup -> Method: %d, Speed: %u", 
                    slave, homing_method, speed_switch);

        // Fault reset
        write_controlword(slave, 0x0080);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // Shutdown -> Switch On -> Enable Operation
        write_controlword(slave, 0x0006);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        write_controlword(slave, 0x0007);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        write_controlword(slave, 0x000F);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        uint16_t sw = read_statusword(slave);
        if (!(sw & 0x04)) {
          RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Drive %d not enabled! Statusword: 0x%04X", slave, sw);
          return hardware_interface::CallbackReturn::ERROR;
        }

        // ==========================================
        // AUTOMATIC HOMING SEQUENCE (Sequential)
        // ==========================================
        RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Homing Slave %d...", slave);

        // Set Homing Mode (mode 6)
        int8_t mode_homing = 6;
        ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode_homing), &mode_homing, EC_TIMEOUTRXM);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // Start Homing (Bit 4 = 1)
        write_controlword(slave, 0x001F);

        // Wait for Homing to complete
        bool homing_complete = false;
        while (!homing_complete) {
            sw = read_statusword(slave);

            // Bit 13: Homing Error
            if (sw & 0x2000) {
                RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Homing error on slave %d! Statusword: 0x%04X", slave, sw);
                return hardware_interface::CallbackReturn::ERROR;
            }

            // Bit 12: Homing Attained
            if (sw & 0x1000) {
                homing_complete = true;
                RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %d homing attained!", slave);
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Poll at 10Hz
            }
        }

        // Stop Homing command
        write_controlword(slave, 0x000F);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // Switch to Profile Position Mode (mode 1)
        int8_t mode_pp = 1;
        ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode_pp), &mode_pp, EC_TIMEOUTRXM);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        // Set command to current actual position initially
        hw_position_commands_[j] = read_actual_position(slave) / counts_per_rev_[j] * 2.0 * M_PI;
        hw_position_states_[j] = hw_position_commands_[j];
    }
  } else {
    // Set default values for fake hardware
    for (size_t j = 0; j < info_.joints.size(); ++j) {
        hw_position_states_[j] = 0.0;
        hw_position_commands_[j] = 0.0;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RASCLHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!use_fake_hardware_) {
    // Shutdown drives
    for (size_t j = 0; j < info_.joints.size(); ++j) {
        write_controlword(j + 1, 0x0006);
    }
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

    static int print_counter = 0;
    bool should_print = (print_counter++ % 100 == 0);

    for (size_t j = 0; j < info_.joints.size(); ++j) {
        int32_t raw_pos = read_actual_position(j + 1);
        hw_position_states_[j] = (raw_pos / counts_per_rev_[j]) * 2.0 * M_PI;

        if (should_print) {
            uint32_t inputs = read_digital_inputs(j + 1);
            RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %zu Digital Inputs (0x60FD): 0x%08X", j + 1, inputs);
        }
    }
  } else {
    for (size_t j = 0; j < info_.joints.size(); ++j) {
        hw_position_states_[j] = hw_position_commands_[j];
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RASCLHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!use_fake_hardware_) {
    static bool toggle_bit = false;
    toggle_bit = !toggle_bit;

    for (size_t j = 0; j < info_.joints.size(); ++j) {
        uint16_t slave = j + 1;
        int32_t target_counts = static_cast<int32_t>((hw_position_commands_[j] / (2.0 * M_PI)) * counts_per_rev_[j]);
        
        // Write target position (0x607A) via SDO
        ecx_SDOwrite(&ecx_context, slave, 0x607A, 0, FALSE, sizeof(target_counts), &target_counts, EC_TIMEOUTRXM);

        // Toggle bit 4 across cycles to create the required rising edge for Profile Position Mode
        // without overloading the EtherCAT mailbox with double-writes!
        if (toggle_bit) {
            write_controlword(slave, 0x003F);
        } else {
            write_controlword(slave, 0x002F); // Bit 4 = 0
        }
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace rascl_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  rascl_hardware_interface::RASCLHardwareInterface, hardware_interface::SystemInterface)
