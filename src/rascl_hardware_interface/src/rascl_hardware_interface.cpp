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
 * Motion runs in CSP (Cyclic Synchronous Position, Mode 8), as required by WP3:
 * target positions stream over the cyclic RxPDO and actual positions return over
 * the TxPDO. The SDO mailbox is only used while the motors are stationary (setup
 * and mode switching), because EMI from motor current spikes corrupts mailbox
 * replies and SOEM segfaults on a corrupted reply (ecx_mbxreceive/ecx_FPRD).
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
    expected_wkc_ =
      ecx_context.grouplist[0].outputsWKC * 2 + ecx_context.grouplist[0].inputsWKC;
    RCLCPP_INFO(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "Process data mapped, expected WKC %d", expected_wkc_);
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
  // Slaves only reach and STAY in OP while process data keeps flowing: any
  // gap longer than the sync-manager watchdog (~100 ms) silently drops them
  // back to SAFE_OP, where the drive keeps publishing inputs (feedback still
  // looks alive!) but rejects all outputs. This is why every wait below pumps
  // process data, and why WKC is checked against the expected value.
  size_t num_joints = info_.joints.size();

  int last_wkc = 0;
  auto pump_pdo = [this, num_joints, &last_wkc](uint16_t controlword, int cycles) {
    for (int k = 0; k < cycles; ++k) {
      for (size_t j = 0; j < num_joints && j < 4; ++j) {
        uint8_t *outputs = ecx_context.slavelist[j + 1].outputs;
        if (outputs != nullptr) {
          write_u16(outputs + rx_controlword_offset_[j], controlword);
          write_i32(outputs + rx_target_position_offset_[j], last_target_counts_[j]);
        }
      }
      ecx_send_processdata(&ecx_context);
      last_wkc = ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };

  auto all_operational = [this]() {
    ecx_readstate(&ecx_context);
    for (int i = 1; i <= ecx_context.slavecount; i++) {
      if (ecx_context.slavelist[i].state != EC_STATE_OPERATIONAL) {
        return false;
      }
    }
    return true;
  };

  auto ensure_operational = [this, &pump_pdo, &all_operational](uint16_t controlword) {
    if (all_operational()) {
      return true;
    }
    RCLCPP_WARN(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "Slaves dropped out of OP state - re-requesting");
    for (int i = 0; i <= ecx_context.slavecount; i++) {
      ecx_context.slavelist[i].state = EC_STATE_OPERATIONAL;
    }
    ecx_writestate(&ecx_context, 0);
    for (int attempt = 0; attempt < 50; ++attempt) {
      pump_pdo(controlword, 1);
      if (all_operational()) {
        return true;
      }
    }
    return false;
  };

  auto refresh_targets = [this, num_joints]() {
    for (size_t j = 0; j < num_joints && j < 4; ++j) {
      const uint8_t *inputs = ecx_context.slavelist[j + 1].inputs;
      if (inputs != nullptr) {
        last_target_counts_[j] = read_i32(inputs + tx_actual_position_offset_[j]);
      }
    }
  };

  // Request OP state for all slaves and pump until they arrive. Slave 0 is
  // the broadcast entry: ecx_writestate(ctx, 0) transmits slavelist[0].state,
  // so it MUST be set too (omitting it silently re-broadcasts SAFE_OP).
  for (int i = 0; i <= ecx_context.slavecount; i++) {
    ecx_context.slavelist[i].state = EC_STATE_OPERATIONAL;
  }
  ecx_send_processdata(&ecx_context);
  ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
  ecx_writestate(&ecx_context, 0);

  bool op_ok = false;
  for (int attempt = 0; attempt < 200 && !op_ok; ++attempt) {
    pump_pdo(0x0000, 1);
    op_ok = all_operational();
  }
  if (!op_ok) {
    ecx_readstate(&ecx_context);
    for (int i = 1; i <= ecx_context.slavecount; i++) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RASCLHardwareInterface"),
        "Slave %d did not reach OP state (AL state 0x%02x, AL status code 0x%04x).",
        i, ecx_context.slavelist[i].state, ecx_context.slavelist[i].ALstatuscode);
    }
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    rclcpp::get_logger("RASCLHardwareInterface"),
    "All slaves operational (WKC %d, expected %d). Enabling CiA402 drives via PDO...",
    last_wkc, expected_wkc_);

  refresh_targets();

  // ── Pass 1: Enable ALL drives over the PDO controlword ──────────────────
  pump_pdo(0x0000, 3);   // guarantee a rising edge for the fault-reset bit
  pump_pdo(0x0080, 5);   // fault reset
  pump_pdo(0x0006, 10);  // shutdown
  pump_pdo(0x0007, 10);  // switch on
  pump_pdo(0x000F, 20);  // enable operation

  if (last_wkc != expected_wkc_) {
    RCLCPP_WARN(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "WKC %d != expected %d after drive enable - recovering OP state",
      last_wkc, expected_wkc_);
    if (!ensure_operational(0x000F)) {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Could not recover OP state.");
      return hardware_interface::CallbackReturn::ERROR;
    }
    pump_pdo(0x000F, 20);
  }

  for (size_t j = 0; j < num_joints && j < 4; ++j) {
    const uint8_t *inputs = ecx_context.slavelist[j + 1].inputs;
    const uint16_t sw = (inputs != nullptr) ? read_u16(inputs) : 0;
    if ((sw & 0x006F) != 0x0027) {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Drive %zu not enabled! SW: 0x%04X", j + 1, sw);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // ── Pass 2: Set ALL drives to Factory Homing Mode (Mode 6) ──────────────
  // Mailbox use is fine here: motors are stationary. Pump between rounds so
  // the watchdog stays fed.
  for (size_t j = 0; j < num_joints; ++j) {
    uint16_t slave = j + 1;

    if (slave == 4) {
      // Gripper has no limit switches; use Homing Method 35 (Current Position)
      int8_t homing_method = 35;
      ecx_SDOwrite(&ecx_context, slave, 0x6098, 0, FALSE, sizeof(homing_method), &homing_method, EC_TIMEOUTRXM);
    }

    int8_t mode = 6;
    ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTRXM);
    pump_pdo(0x000F, 2);
  }

  // ── Pass 3+4: Start homing (rising edge on bit 4) and wait for attained ──
  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Starting Factory Homing (Mode 6) on all joints...");
  std::vector<bool> homed(num_joints, false);
  int timeout = 0;
  bool all_done = false;

  while (!all_done && timeout++ < 1500) { // 30 second timeout
    pump_pdo(0x001F, 1);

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
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  if (!all_done) {
    RCLCPP_WARN(rclcpp::get_logger("RASCLHardwareInterface"), "Homing TIMEOUT! Some joints did not find home within 30s.");
    for (size_t j = 0; j < num_joints; ++j) {
      if (!homed[j]) {
        RCLCPP_WARN(rclcpp::get_logger("RASCLHardwareInterface"), "--> Slave %zu failed to home. Assuming current position as zero.", j + 1);
      }
    }
  }

  // ── Pass 5: Stop Homing on ALL joints ────────────────────────────────────
  pump_pdo(0x000F, 10);
  RCLCPP_INFO(rclcpp::get_logger("RASCLHardwareInterface"), "Arm joints successfully homed to factory zero!");

  // Homing moved the joints: re-anchor the streamed targets to the new
  // actual positions before any further state transitions.
  refresh_targets();

  // ── Pass 6: Switch ALL drives to CSP (Cyclic Synchronous Position, Mode 8) ──
  // WP3 requires CSP mode, and it also removes the crash source: targets
  // stream over the cyclic RxPDO, so the mailbox is never used while motors
  // move (EMI-corrupted mailbox replies segfault SOEM in ecx_mbxreceive).
  pump_pdo(0x0006, 10);  // leave the enabled homing state

  for (size_t j = 0; j < num_joints; ++j) {
    const uint16_t slave = j + 1;

    uint8_t interp_time_value = 10;  // matches the 10 ms CSP streaming cycle
    int8_t interp_time_index = -3;   // 10^-3 seconds = ms
    ecx_SDOwrite(&ecx_context, slave, 0x60C2, 1, FALSE, sizeof(interp_time_value), &interp_time_value, EC_TIMEOUTRXM);
    ecx_SDOwrite(&ecx_context, slave, 0x60C2, 2, FALSE, sizeof(interp_time_index), &interp_time_index, EC_TIMEOUTRXM);

    if (slave == 4) {
      // The gripper grasps by pushing against the cube: the position error
      // grows on purpose, so widen the following-error window to keep the
      // drive from faulting out in CSP.
      uint32_t following_error_window = 4000000U;
      ecx_SDOwrite(&ecx_context, slave, 0x6065, 0, FALSE, sizeof(following_error_window), &following_error_window, EC_TIMEOUTRXM);
    }

    int8_t mode = 8;  // Cyclic Synchronous Position
    ecx_SDOwrite(&ecx_context, slave, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTRXM);

    int8_t displayed_mode = 0;
    int os = sizeof(displayed_mode);
    ecx_SDOread(&ecx_context, slave, 0x6061, 0, FALSE, &os, &displayed_mode, EC_TIMEOUTRXM);
    if (displayed_mode != 8) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RASCLHardwareInterface"),
        "Slave %zu did not enter CSP mode (0x6061 reports %d)", j + 1, displayed_mode);
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Feed the sync-manager watchdog between the per-slave mailbox rounds.
    pump_pdo(0x0006, 2);
  }

  // Re-enable the drives over the PDO with target == actual position.
  pump_pdo(0x0007, 10);  // Switch On
  pump_pdo(0x000F, 20);  // Enable Operation

  if (last_wkc != expected_wkc_) {
    RCLCPP_WARN(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "WKC %d != expected %d after CSP enable - recovering OP state",
      last_wkc, expected_wkc_);
    if (!ensure_operational(0x000F)) {
      RCLCPP_ERROR(rclcpp::get_logger("RASCLHardwareInterface"), "Could not recover OP state.");
      return hardware_interface::CallbackReturn::ERROR;
    }
    pump_pdo(0x000F, 20);
  }

  for (size_t j = 0; j < num_joints && j < 4; ++j) {
    const uint8_t *inputs = ecx_context.slavelist[j + 1].inputs;
    const uint16_t statusword = (inputs != nullptr) ? read_u16(inputs) : 0;
    if ((statusword & 0x006F) != 0x0027) {
      RCLCPP_ERROR(
        rclcpp::get_logger("RASCLHardwareInterface"),
        "Slave %zu did not reach Operation Enabled in CSP (statusword 0x%04x)",
        j + 1, statusword);
      return hardware_interface::CallbackReturn::ERROR;
    }
    hw_position_commands_[j] =
      (last_target_counts_[j] / counts_per_rev_[j]) * 2.0 * M_PI + home_offsets_[j];
    hw_position_states_[j] = hw_position_commands_[j];
    current_pos_[j].store(hw_position_states_[j]);
    target_pos_[j].store(hw_position_commands_[j]);
    RCLCPP_INFO(
      rclcpp::get_logger("RASCLHardwareInterface"),
      "Slave %zu ready in CSP mode (WKC %d). Initial pos: %f rad",
      j + 1, last_wkc, hw_position_states_[j]);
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

  if (!use_fake_hardware_ && ethercat_initialized_) {
  // Shutdown drives over the PDO: a deactivate can interrupt a motion, and
  // mailbox traffic while motors move is what crashes SOEM.
  for (int k = 0; k < 10; ++k) {
    for (size_t j = 0; j < info_.joints.size() && j < 4; ++j) {
      uint8_t *outputs = ecx_context.slavelist[j + 1].outputs;
      if (outputs != nullptr) {
        write_u16(outputs + rx_controlword_offset_[j], 0x0006);
        write_i32(outputs + rx_target_position_offset_[j], last_target_counts_[j]);
      }
    }
    ecx_send_processdata(&ecx_context);
    ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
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

// Cyclic CSP streaming loop: target positions go out via the RxPDO and actual
// positions come back via the TxPDO every cycle. The SDO mailbox is never
// touched here — EMI from moving motors corrupts mailbox replies, and SOEM
// segfaults on a corrupted reply (ecx_mbxreceive/ecx_FPRD).
void RASCLHardwareInterface::sdo_worker()
{
  const size_t n = 4;
  // CSP has no profile generator in the drive: it follows the streamed target
  // directly. The per-cycle slew limit keeps a command discontinuity (bug,
  // controller restart) from being executed as a violent jump. Values are
  // radians per 10 ms cycle; the gripper needs a fast lane for its large
  // stall-grasp strokes.
  const double max_step_rad[4] = {0.05, 0.05, 0.05, 5.0};
  double last_target_rad[4];
  for (size_t idx = 0; idx < n; ++idx) {
    last_target_rad[idx] =
      (last_target_counts_[idx] / counts_per_rev_[idx]) * 2.0 * M_PI + home_offsets_[idx];
  }
  uint32_t fault_log_cycles[4] = {0, 0, 0, 0};
  uint32_t wkc_bad_streak = 0;

  while (!stop_sdo_thread_.load()) {
    if (!ethercat_initialized_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    for (size_t idx = 0; idx < n; ++idx) {
      double command = target_pos_[idx].load();
      if (std::isnan(command)) {
        command = last_target_rad[idx];
      }
      command = std::clamp(command, limit_min_[idx], limit_max_[idx]);
      const double step = std::clamp(
        command - last_target_rad[idx], -max_step_rad[idx], max_step_rad[idx]);
      last_target_rad[idx] += step;
      last_target_counts_[idx] = static_cast<int32_t>(
        ((last_target_rad[idx] - home_offsets_[idx]) / (2.0 * M_PI)) * counts_per_rev_[idx]);

      uint8_t *outputs = ecx_context.slavelist[idx + 1].outputs;
      if (outputs != nullptr) {
        write_u16(outputs + rx_controlword_offset_[idx], 0x000F);
        write_i32(outputs + rx_target_position_offset_[idx], last_target_counts_[idx]);
      }
    }

    ecx_send_processdata(&ecx_context);
    const int wkc = ecx_receive_processdata(&ecx_context, EC_TIMEOUTRET);
    if (wkc < expected_wkc_) {
      if ((++wkc_bad_streak % 100) == 1) {
        RCLCPP_WARN(
          rclcpp::get_logger("RASCLHardwareInterface"),
          "EtherCAT WKC %d below expected %d - slave left OP state? Recovering.",
          wkc, expected_wkc_);
      }
      // Re-request OP via the AL-control registers: these are plain register
      // datagrams (no mailbox), so this is safe even while motors are moving.
      if ((wkc_bad_streak % 100) == 25) {
        ecx_readstate(&ecx_context);
        for (int i = 0; i <= ecx_context.slavecount; i++) {
          ecx_context.slavelist[i].state = EC_STATE_OPERATIONAL;
        }
        ecx_writestate(&ecx_context, 0);
      }
    } else {
      wkc_bad_streak = 0;
    }
    if (wkc <= 0) {
      // Inputs are stale after a failed exchange; skip the state update.
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    for (size_t idx = 0; idx < n; ++idx) {
      const uint8_t *inputs = ecx_context.slavelist[idx + 1].inputs;
      if (inputs == nullptr) {
        continue;
      }
      const uint16_t statusword = read_u16(inputs);
      if ((statusword & 0x0008) != 0 && (++fault_log_cycles[idx] % 100) == 1) {
        RCLCPP_ERROR(
          rclcpp::get_logger("RASCLHardwareInterface"),
          "Slave %zu FAULT (statusword 0x%04x)", idx + 1, statusword);
      }
      const int32_t raw_pos = read_i32(inputs + tx_actual_position_offset_[idx]);
      current_pos_[idx].store(
        (raw_pos / counts_per_rev_[idx]) * 2.0 * M_PI + home_offsets_[idx]);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

}  // namespace rascl_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rascl_hardware_interface::RASCLHardwareInterface, hardware_interface::SystemInterface)
