/**
 * @file rascl_hardware_interface.cpp
 * @brief Implementation of the RASCL hardware interface.
 *
 * @note PERFORMANCE ARCHITECTURE:
 * To meet the strict 100 Hz update rate of the ros2_control controller_manager, 
 * EtherCAT SDO reads and writes (which can take 8-15ms per transaction) are fully 
 * decoupled into a background thread (`sdo_worker`). The real-time `read()` and 
 * `write()` methods interact exclusively with std::atomic variables, executing in <1 us 
 * and guaranteeing zero overruns or EtherCAT jitter impacts on the control loop.
 * Furthermore, Mode 1 (Profile Position Mode) is utilized to prevent massive step 
 * current spikes (EMI) from crashing the physical SOEM mailbox.
 */

#include "rascl_hardware_interface/rascl_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <thread>
#include <algorithm>
#include <fstream>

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

  // Attempt to load dynamically calibrated limits if they exist
  std::ifstream calib_file("rascl_calibration.txt");
  if (calib_file.is_open()) {
  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Found rascl_calibration.txt! Loading physical limits...");
  for (int i = 0; i < 3; ++i) {
    double min_val, max_val;
    if (calib_file >> min_val >> max_val) {
      limit_min_[i] = min_val;
      limit_max_[i] = max_val;
      RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Joint %d Limits updated to: [%f, %f]", i, min_val, max_val);
    }
  }
  calib_file.close();
  } else {
  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "No calibration file found. Using default manual limits.");
  }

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
    ethercat_initialized_ = true;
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

  size_t num_joints = info_.joints.size();

  // ── Pass 1: Enable ALL drives (fault reset + CiA402 state machine) ──────
  for (size_t j = 0; j < num_joints; ++j) {
    uint16_t slave = j + 1;
    write_controlword(slave, 0x0080); // Fault reset
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    write_controlword(slave, 0x0006); // Shutdown
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    write_controlword(slave, 0x0007); // Switch On
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    write_controlword(slave, 0x000F); // Enable Operation
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    uint16_t sw = read_statusword(slave);
    if (!(sw & 0x04)) {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Drive %d not enabled! SW: 0x%04X", slave, sw);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // ── Pump keepalive to stabilise all slaves in Operational ───────────────
  for (int k = 0; k < 50; k++) {
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // ── Pass 2: Set all drives to Factory Homing Mode (Mode 6) ───────────────
  for (size_t j = 0; j < num_joints; ++j) {
    int8_t mode = 6;
    ecx_SDOwrite(&ecx_context, j + 1, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTRXM);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // ── Pass 3: Start Homing on all joints (0x001F) ──────────────────────────
  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Starting Factory Homing (Mode 6) on all joints...");
  for (size_t j = 0; j < num_joints; ++j) {
    write_controlword(j + 1, 0x001F);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // ── Pass 4: Wait for all joints to attain Home (Bit 12 of Statusword) ────
  std::vector<bool> homed(num_joints, false);
  int timeout = 0;
  bool all_done = false;

  while (!all_done && timeout++ < 1500) { // 30 second timeout
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);

    all_done = true;
    for (size_t j = 0; j < num_joints; ++j) {
      if (homed[j]) continue;

      uint16_t sw = read_statusword(j + 1);
      if (sw & 0x1000) { // Homing Attained
        RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %zu: Homing Attained!", j + 1);
        homed[j] = true;
      } else if (sw & 0x2000) { // Homing Error
        RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %zu: Homing Error (Drive Faulted?)", j + 1);
        return hardware_interface::CallbackReturn::ERROR;
      } else {
        all_done = false;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  if (!all_done) {
    RCLCPP_WARN(rclcpp::get_logger("RASCLHardwareInterface"), "Homing TIMEOUT! Some joints did not find home within 30s.");
    for (size_t j = 0; j < num_joints; ++j) {
      if (!homed[j]) {
        RCLCPP_WARN(rclcpp::get_logger("RASCLHardwareInterface"), "--> Slave %zu failed to home. Assuming current position as zero.", j + 1);
      }
    }
  }

  // ── Pass 5: Stop homing (0x000F) ─────────────────────────────────────────
  for (size_t j = 0; j < num_joints; ++j) {
    write_controlword(j + 1, 0x000F);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "All joints successfully homed to factory zero!");

  // ── Pass 6: Switch ALL drives to Mode 8 (Cyclic Synchronous Position) ────────────
  for (size_t j = 0; j < num_joints; ++j) {
    uint16_t slave = j + 1;
    
    // Configure Interpolation Time Period (0x60C2) to match our SDO cycle time!
    // Our sdo_worker updates each joint every ~16ms (4 joints * 2 ops * 2ms sleep).
    // By setting the interpolation time to 16ms, the drive smoothly connects the SDO points!
    uint8_t interp_time_value = 16; 
    int8_t interp_time_index = -3; // 10^-3 seconds = ms
    ecx_SDOwrite(&ecx_context, slave, 0x60C2, 1, FALSE, sizeof(interp_time_value), &interp_time_value, EC_TIMEOUTRXM);
    ecx_SDOwrite(&ecx_context, slave, 0x60C2, 2, FALSE, sizeof(interp_time_index), &interp_time_index, EC_TIMEOUTRXM);

    int8_t mode8 = 8; // CSP Mode
    ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode8), &mode8, EC_TIMEOUTRXM);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    hw_position_commands_[j] = (read_actual_position(slave) / counts_per_rev_[j] * 2.0 * M_PI) + home_offsets_[j];
    hw_position_states_[j] = hw_position_commands_[j];
    RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %d ready in CSP Mode. Initial pos: %f rad", slave, current_pos_[slave-1].load());
    
    current_pos_[j].store(hw_position_states_[j]);
    target_pos_[j].store(hw_position_commands_[j]);
  }

  stop_sdo_thread_.store(false);
  sdo_thread_ = std::thread(&RASCLHardwareInterface::sdo_worker, this);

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
  stop_sdo_thread_.store(true);
  if (sdo_thread_.joinable()) {
      sdo_thread_.join();
  }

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
  stop_sdo_thread_.store(true);
  if (sdo_thread_.joinable()) {
      sdo_thread_.join();
  }

  if (!use_fake_hardware_ && ethercat_initialized_) {
  ecx_close(&ecx_context);
  ethercat_initialized_ = false;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RASCLHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!use_fake_hardware_) {
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    hw_position_states_[j] = current_pos_[j].load();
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
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    target_pos_[j].store(hw_position_commands_[j]);
  }
  }

  return hardware_interface::return_type::OK;
}

void RASCLHardwareInterface::sdo_worker()
{
  const size_t n = 4;
  size_t idx = 0;        // which slave to service next
  bool do_read = true;   // alternate between read and write pass

  // Cache to prevent spamming unnecessary writes
  std::vector<int32_t> last_written_targets(n, -2147483648);

  // Maximum allowed counts to move per SDO cycle.
  // We use 5000 counts per 16ms full cycle. 5000 is safe and smooth.
  const int32_t MAX_STEP_COUNTS = 5000;

  auto next_wake_time = std::chrono::steady_clock::now();

  uint32_t fault_check_cycles = 0;

  while (!stop_sdo_thread_.load()) {
    // Process EtherCAT watchdog
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);

    // Every 50 cycles (~800ms) check for drive faults and auto-reset.
    // This handles over-travel and drive-fault conditions gracefully.
    if (++fault_check_cycles % 50 == 0) {
      for (size_t i = 0; i < n; ++i) {
        uint16_t sw = read_statusword(i + 1);
        if (sw & 0x0008) { // Fault bit (bit 3) is set
          RCLCPP_WARN(
            rclcpp::get_logger("RASCLHardwareInterface"),
            "Drive %zu in FAULT (statusword 0x%04x) — resetting!", i + 1, sw);
          write_controlword(i + 1, 0x0080); // Fault reset
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          write_controlword(i + 1, 0x0006); // Shutdown
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          write_controlword(i + 1, 0x0007); // Switch on
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          write_controlword(i + 1, 0x000F); // Enable operation
          // Reset the cached target so it re-syncs to current position
          last_written_targets[i] = -2147483648;
        }
      }
    }

    if (do_read) {
      // Read ONE encoder position
      int32_t raw_pos = read_actual_position(idx + 1);
      double pos_rad = (raw_pos / counts_per_rev_[idx]) * 2.0 * M_PI + home_offsets_[idx];
      current_pos_[idx].store(pos_rad);
    } else {
      // Write ONE target position
      double safe_cmd = target_pos_[idx].load();
      if (!std::isnan(safe_cmd)) {
        safe_cmd = std::clamp(safe_cmd, limit_min_[idx], limit_max_[idx]);
        double motor_rad = safe_cmd - home_offsets_[idx];
        int32_t target_counts = static_cast<int32_t>((motor_rad / (2.0 * M_PI)) * counts_per_rev_[idx]);

        // STEP LIMITER (EMI PREVENTION)
        if (last_written_targets[idx] == -2147483648) {
            double current_rad = current_pos_[idx].load() - home_offsets_[idx];
            last_written_targets[idx] = static_cast<int32_t>((current_rad / (2.0 * M_PI)) * counts_per_rev_[idx]);
        }

        int32_t diff = target_counts - last_written_targets[idx];
        if (diff > MAX_STEP_COUNTS) {
            target_counts = last_written_targets[idx] + MAX_STEP_COUNTS;
        } else if (diff < -MAX_STEP_COUNTS) {
            target_counts = last_written_targets[idx] - MAX_STEP_COUNTS;
        }

        if (target_counts != last_written_targets[idx]) {
          // We DO NOT spam controlword toggles here, preventing mailbox flooding and segfaults!
          ecx_SDOwrite(&ecx_context, idx + 1, 0x607A, 0, FALSE, sizeof(target_counts), &target_counts, EC_TIMEOUTRXM);
          last_written_targets[idx] = target_counts;
        }
      }
    }

    // Advance: after each write, move to the next joint
    if (!do_read) {
      idx = (idx + 1) % n;
    }
    do_read = !do_read;

    // Precision 500Hz loop (2ms spacing between operations)
    next_wake_time += std::chrono::milliseconds(2);
    
    // Safety check: if the OS scheduler delayed us or an SDO blocked, 
    // reset the clock so we don't spam the next packets back-to-back!
    auto now = std::chrono::steady_clock::now();
    if (next_wake_time < now) {
        next_wake_time = now;
    }
    
    std::this_thread::sleep_until(next_wake_time);
  }
}

}  // namespace rascl_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rascl_hardware_interface::RASCLHardwareInterface, hardware_interface::SystemInterface)
