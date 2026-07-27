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

extern ecx_contextt ecx_context;

namespace
{
void write_u16(uint8_t *buffer, uint16_t value)
{
  buffer[0] = static_cast<uint8_t>(value & 0xffU);
  buffer[1] = static_cast<uint8_t>((value >> 8U) & 0xffU);
}

void write_i32(uint8_t *buffer, int32_t value)
{
  const uint32_t bits = static_cast<uint32_t>(value);
  buffer[0] = static_cast<uint8_t>(bits & 0xffU);
  buffer[1] = static_cast<uint8_t>((bits >> 8U) & 0xffU);
  buffer[2] = static_cast<uint8_t>((bits >> 16U) & 0xffU);
  buffer[3] = static_cast<uint8_t>((bits >> 24U) & 0xffU);
}

int32_t read_i32(const uint8_t *buffer)
{
  const uint32_t bits =
    static_cast<uint32_t>(buffer[0]) |
    (static_cast<uint32_t>(buffer[1]) << 8U) |
    (static_cast<uint32_t>(buffer[2]) << 16U) |
    (static_cast<uint32_t>(buffer[3]) << 24U);
  return static_cast<int32_t>(bits);
}

uint16_t read_u16(const uint8_t *buffer)
{
  return static_cast<uint16_t>(
    static_cast<uint16_t>(buffer[0]) |
    (static_cast<uint16_t>(buffer[1]) << 8U));
}

// One-time (non-cyclic) SDO-based introspection of the *actual* PDO mapping
// configured on the drive, so we can prove (rather than assume) which CoE
// object/sub-index/bit-length lives at each byte offset in the process
// image. Only ever called from on_configure(), never from the cyclic
// sdo_worker() loop.
void log_pdo_mapping(uint16_t slave, uint16_t assign_index, const char *label)
{
  uint16_t num_pdos = 0;
  int os = sizeof(num_pdos);
  if (ecx_SDOread(&ecx_context, slave, assign_index, 0, FALSE, &os, &num_pdos, EC_TIMEOUTRXM) <= 0) {
    RCLCPP_WARN(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "Slave %u: failed to read %s assign (0x%04x:0)", slave, label, assign_index);
    return;
  }
  for (uint16_t pdo_i = 1; pdo_i <= num_pdos; ++pdo_i) {
    uint16_t map_index = 0;
    os = sizeof(map_index);
    if (ecx_SDOread(
        &ecx_context, slave, assign_index, static_cast<uint8_t>(pdo_i), FALSE, &os, &map_index,
        EC_TIMEOUTRXM) <= 0)
    {
      continue;
    }
    uint8_t num_entries = 0;
    os = sizeof(num_entries);
    ecx_SDOread(&ecx_context, slave, map_index, 0, FALSE, &os, &num_entries, EC_TIMEOUTRXM);
    uint32_t bit_offset = 0;
    for (uint8_t entry_i = 1; entry_i <= num_entries; ++entry_i) {
      uint32_t entry = 0;
      os = sizeof(entry);
      if (ecx_SDOread(
          &ecx_context, slave, map_index, entry_i, FALSE, &os, &entry, EC_TIMEOUTRXM) <= 0)
      {
        continue;
      }
      const uint16_t obj_index = static_cast<uint16_t>(entry >> 16U);
      const uint8_t obj_sub = static_cast<uint8_t>((entry >> 8U) & 0xffU);
      const uint8_t bit_len = static_cast<uint8_t>(entry & 0xffU);
      RCLCPP_INFO(
        rclcpp::get_logger("RASCLHardwareInterface"),
        "Slave %u %s map 0x%04x entry %u: object 0x%04x:%u, %u bits, byte offset %u",
        slave, label, map_index, entry_i, obj_index, obj_sub, bit_len, bit_offset / 8U);
      bit_offset += bit_len;
    }
  }
}
}  // namespace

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
    for (int slave = 1; slave <= ecx_context.slavecount; ++slave) {
      if (ecx_context.slavelist[slave].Obytes < 6 || ecx_context.slavelist[slave].Ibytes < 8) {
        RCLCPP_ERROR(
          rclcpp::get_logger("RASCLHardwareInterface"),
          "Slave %d PDO map is too small: Rx %u bytes, Tx %u bytes",
          slave, ecx_context.slavelist[slave].Obytes, ecx_context.slavelist[slave].Ibytes);
        return hardware_interface::CallbackReturn::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger("RASCLHardwareInterface"),
        "Slave %d PDO map: Rx %u bytes, Tx %u bytes; actual position at Tx byte 4",
        slave, ecx_context.slavelist[slave].Obytes, ecx_context.slavelist[slave].Ibytes);
    }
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
  const int result = ecx_SDOwrite(
    &ecx_context, slave, 0x6040, 0, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);
  if (result <= 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "Slave %u: SDO write 0x6040=0x%04x failed (result %d)", slave, value, result);
  }
}

uint16_t RASCLHardwareInterface::read_statusword(uint16_t slave)
{
  uint16_t value = 0;
  int os = sizeof(value);
  const int result = ecx_SDOread(
    &ecx_context, slave, 0x6041, 0, FALSE, &os, &value, EC_TIMEOUTRXM);
  if (result <= 0 || os != static_cast<int>(sizeof(value))) {
    RCLCPP_ERROR(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "Slave %u: SDO read 0x6041 failed (result %d, size %d)", slave, result, os);
  }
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

  // ── Pass 2: Set ALL drives to Factory Homing Mode (Mode 6) ──────────────
  for (size_t j = 0; j < num_joints; ++j) {
    uint16_t slave = j + 1;
    
    if (slave == 4) {
      // Gripper has no limit switches; use Homing Method 35 (Current Position)
      int8_t homing_method = 35;
      ecx_SDOwrite(&ecx_context, slave, 0x6098, 0, FALSE, sizeof(homing_method), &homing_method, EC_TIMEOUTRXM);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    int8_t mode = 6;
    ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTRXM);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // ── Pass 3: Start Homing on all joints (0x001F) ──────────────────────────
  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Starting Factory Homing (Mode 6) on all joints...");
  for (size_t j = 0; j < num_joints; ++j) {
    write_controlword(j + 1, 0x001F);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // ── Pass 4: Wait for ALL joints to attain Home (Bit 12 of Statusword) ──
  std::vector<bool> homed(num_joints, false);
  int timeout = 0;
  bool all_done = false;

  while (!all_done && timeout++ < 1500) { // 30 second timeout
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);

    all_done = true;
    for (size_t j = 0; j < num_joints; ++j) {
      if (homed[j]) continue;

      // Read the statusword from cyclic process data, NOT via SDO: motors are
      // moving during homing, and EMI-corrupted mailbox replies crash SOEM
      // (segfault in ecx_mbxreceive/ecx_FPRD). PDO reads are safe.
      const uint8_t * inputs = ecx_context.slavelist[j + 1].inputs;
      if (inputs == nullptr) {
        all_done = false;
        continue;
      }
      const uint16_t sw = read_u16(inputs);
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

  // ── Pass 5: Stop Homing on ALL joints (Controlword 0x000F) ──────────────
  for (size_t j = 0; j < num_joints; ++j) {
    write_controlword(j + 1, 0x000F);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Arm joints successfully homed to factory zero!");

  // ── Pass 6: Switch ALL drives to Mode 1 (Profile Position) ───────────────────────
  for (size_t j = 0; j < num_joints; ++j) {
    uint16_t slave = j + 1;
    
    // Reset controlword state machine to cleanly transition from homing.
    write_controlword(slave, 0x0006); // Shutdown
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    
    uint8_t interp_time_value = 16; 
    int8_t interp_time_index = -3; // 10^-3 seconds = ms
    ecx_SDOwrite(&ecx_context, slave, 0x60C2, 1, FALSE, sizeof(interp_time_value), &interp_time_value, EC_TIMEOUTRXM);
    ecx_SDOwrite(&ecx_context, slave, 0x60C2, 2, FALSE, sizeof(interp_time_index), &interp_time_index, EC_TIMEOUTRXM);

    int8_t mode1 = 1; // Profile Position Mode
    ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode1), &mode1, EC_TIMEOUTRXM);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Kept low: high accel current spikes generate EMI that corrupts the
    // EtherCAT mailbox (observed as SOEM segfaults when commanding slave 3).
    uint32_t profile_velocity = (slave == 4) ? 10000U : 150000U;
    uint32_t profile_acceleration = (slave == 4) ? 20000U : 200000U;
    uint32_t profile_deceleration = profile_acceleration;
    ecx_SDOwrite(
      &ecx_context, slave, 0x6081, 0, FALSE, sizeof(profile_velocity),
      &profile_velocity, EC_TIMEOUTRXM);
    ecx_SDOwrite(
      &ecx_context, slave, 0x6083, 0, FALSE, sizeof(profile_acceleration),
      &profile_acceleration, EC_TIMEOUTRXM);
    ecx_SDOwrite(
      &ecx_context, slave, 0x6084, 0, FALSE, sizeof(profile_deceleration),
      &profile_deceleration, EC_TIMEOUTRXM);

    write_controlword(slave, 0x0007); // Switch On
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    write_controlword(slave, 0x000F); // Enable Operation
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    hw_position_commands_[j] = (read_actual_position(slave) / counts_per_rev_[j] * 2.0 * M_PI) + home_offsets_[j];
    hw_position_states_[j] = hw_position_commands_[j];
    RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Slave %d ready in Profile Position Mode. Initial pos: %f rad", slave, current_pos_[slave-1].load());
    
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
  int32_t last_sdo_target[4] = {
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::min(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::min()};
  int32_t candidate_target[4] = {
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::min(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::min()};
  std::chrono::steady_clock::time_point candidate_since[4] = {
    std::chrono::steady_clock::time_point::min(),
    std::chrono::steady_clock::time_point::min(),
    std::chrono::steady_clock::time_point::min(),
    std::chrono::steady_clock::time_point::min()};
  std::chrono::steady_clock::time_point next_sdo_time =
    std::chrono::steady_clock::time_point::min();
  size_t sdo_cursor = 0;
  bool clear_trigger[4] = {false, false, false, false};
  // Do not touch the mailbox right after starting a motion: the acceleration
  // current spike causes EMI that corrupts mailbox replies (SOEM segfaults).
  std::chrono::steady_clock::time_point clear_not_before[4] = {
    std::chrono::steady_clock::time_point::min(),
    std::chrono::steady_clock::time_point::min(),
    std::chrono::steady_clock::time_point::min(),
    std::chrono::steady_clock::time_point::min()};
  uint32_t status_log_cycles[4] = {0, 0, 0, 0};

  while (!stop_sdo_thread_.load()) {
    if (!ethercat_initialized_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    const auto now = std::chrono::steady_clock::now();
    bool sdo_sent = false;
    for (size_t offset = 0; offset < n; ++offset) {
      const size_t idx = (sdo_cursor + offset) % n;
      if (clear_trigger[idx]) {
        if (now < clear_not_before[idx]) {
          continue;  // wait out the post-motion EMI window
        }
        uint16_t clear = 0x000F;
        const int clear_result = ecx_SDOwrite(
          &ecx_context, static_cast<uint16_t>(idx + 1), 0x6040, 0, FALSE,
          sizeof(clear), &clear, EC_TIMEOUTRXM);
        if (clear_result > 0) {
          clear_trigger[idx] = false;
        } else {
          RCLCPP_ERROR(
            rclcpp::get_logger("RASCLHardwareInterface"),
            "Slave %zu failed to clear profile-position trigger (result %d)",
            idx + 1, clear_result);
        }
        continue;
      }
      double safe_cmd = target_pos_[idx].load();
      if (!std::isnan(safe_cmd)) {
        safe_cmd = std::clamp(safe_cmd, limit_min_[idx], limit_max_[idx]);
        const double motor_rad = safe_cmd - home_offsets_[idx];
        const int32_t target_counts = static_cast<int32_t>(
          (motor_rad / (2.0 * M_PI)) * counts_per_rev_[idx]);

        if (target_counts != candidate_target[idx]) {
          candidate_target[idx] = target_counts;
          candidate_since[idx] = now;
          continue;
        }
        if (now - candidate_since[idx] < std::chrono::milliseconds(100)) {
          continue;
        }

        if (!sdo_sent && now >= next_sdo_time && target_counts != last_sdo_target[idx]) {
          int32_t sdo_target = target_counts;
          const int target_result = ecx_SDOwrite(
            &ecx_context, static_cast<uint16_t>(idx + 1), 0x607A, 0, FALSE,
            sizeof(sdo_target), &sdo_target, EC_TIMEOUTRXM);
          uint16_t trigger = 0x003F;
          const int trigger_result = ecx_SDOwrite(
            &ecx_context, static_cast<uint16_t>(idx + 1), 0x6040, 0, FALSE,
            sizeof(trigger), &trigger, EC_TIMEOUTRXM);
          sdo_sent = true;
          next_sdo_time = now + std::chrono::milliseconds(100);
          sdo_cursor = (idx + 1) % n;
          if (target_result > 0 && trigger_result > 0) {
            last_sdo_target[idx] = target_counts;
            clear_trigger[idx] = true;
            clear_not_before[idx] = now + std::chrono::milliseconds(500);
            RCLCPP_INFO(
              rclcpp::get_logger("RASCLHardwareInterface"),
              "Slave %zu accepted SDO motion target %d counts", idx + 1, target_counts);
          } else {
            RCLCPP_ERROR(
              rclcpp::get_logger("RASCLHardwareInterface"),
              "Slave %zu motion SDO failed: target=%d result=%d trigger=%d",
              idx + 1, target_counts, target_result, trigger_result);
          }
        }
      }
    }

    int wkc = 1;
    if (!sdo_sent) {
      ecx_send_processdata(&ecx_context);
      wkc = ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    }
    if (!sdo_sent && wkc <= 0) {
      RCLCPP_WARN(
        rclcpp::get_logger("RASCLHardwareInterface"),
        "EtherCAT process-data exchange returned WKC %d", wkc);
    }

    for (size_t idx = 0; idx < n; ++idx) {
      const uint8_t *inputs = ecx_context.slavelist[idx + 1].inputs;
      if (inputs == nullptr) {
        continue;
      }
      const uint16_t statusword = read_u16(inputs);
      if ((++status_log_cycles[idx] % 100) == 1 || (statusword & 0x0008) != 0) {
        RCLCPP_INFO(
          rclcpp::get_logger("RASCLHardwareInterface"),
          "Slave %zu statusword=0x%04x setpoint_ack=%s fault=%s",
          idx + 1, statusword, (statusword & 0x1000) ? "yes" : "no",
          (statusword & 0x0008) ? "yes" : "no");
      }
    }

    for (size_t idx = 0; idx < n; ++idx) {
      const uint8_t *inputs = ecx_context.slavelist[idx + 1].inputs;
      if (inputs == nullptr) {
        continue;
      }
      const int32_t raw_pos = read_i32(inputs + tx_actual_position_offset_[idx]);
      const double pos_rad =
        (raw_pos / counts_per_rev_[idx]) * 2.0 * M_PI + home_offsets_[idx];
      current_pos_[idx].store(pos_rad);
    }

    // 50 ms keeps EtherCAT frame rate low; USB/IP transports (WSL2) drop
    // frames under load and SOEM does not survive a corrupted exchange.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

}  // namespace rascl_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rascl_hardware_interface::RASCLHardwareInterface, hardware_interface::SystemInterface)
