#ifndef RASCL_HARDWARE_INTERFACE__RASCL_HARDWARE_INTERFACE_HPP_
#define RASCL_HARDWARE_INTERFACE__RASCL_HARDWARE_INTERFACE_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>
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

/**
 * @class RASCLHardwareInterface
 * @brief Hardware interface for the RASCL robotic arm via EtherCAT (SOEM).
 *
 * This class implements a ros2_control SystemInterface that communicates with
 * Faulhaber MC5004 drives via EtherCAT using the Simple Open EtherCAT Master (SOEM) library.
 * To achieve high-frequency control loop updates (e.g., 100 Hz) without blocking the
 * real-time thread due to EtherCAT SDO jitter, the SDO operations are decoupled
 * into a dedicated background worker thread (`sdo_worker`).
 */
class RASCLHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RASCLHardwareInterface)

  /**
   * @brief Initialization of the hardware interface from the URDF.
   * @param info Contains hardware parameters and joint limits from the URDF.
   * @return SUCCESS if initialized successfully, ERROR otherwise.
   */
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  /**
   * @brief Exports the state interfaces (position).
   * @return A vector of state interfaces bound to internal hardware states.
   */
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /**
   * @brief Exports the command interfaces (position).
   * @return A vector of command interfaces bound to internal hardware commands.
   */
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /**
   * @brief Configures the hardware interface.
   * @param previous_state The previous lifecycle state.
   * @return SUCCESS if configuration succeeded.
   */
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Activates the hardware interface, performing EtherCAT initialization and homing.
   * @param previous_state The previous lifecycle state.
   * @return SUCCESS if activation succeeded.
   */
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Deactivates the hardware interface, stopping the background SDO thread.
   * @param previous_state The previous lifecycle state.
   * @return SUCCESS if deactivation succeeded.
   */
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Cleans up the hardware interface, closing the EtherCAT connection.
   * @param previous_state The previous lifecycle state.
   * @return SUCCESS if cleanup succeeded.
   */
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Reads the current states from the hardware.
   * @details This function is fully decoupled from EtherCAT I/O. It simply reads
   * from thread-safe atomic variables populated by the `sdo_worker` thread.
   * @param time The current time.
   * @param period The time passed since the last call to read.
   * @return OK if successful.
   */
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief Writes the current commands to the hardware.
   * @details This function is fully decoupled from EtherCAT I/O. It simply writes
   * to thread-safe atomic variables consumed by the `sdo_worker` thread.
   * @param time The current time.
   * @param period The time passed since the last call to write.
   * @return OK if successful.
   */
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// Whether to bypass physical hardware interaction (simulation mode).
  bool use_fake_hardware_;
  /// The network adapter to use for EtherCAT (e.g., "enp2s0").
  std::string adapter_;
  /// Whether the EtherCAT context is initialized and needs cleanup.
  bool ethercat_initialized_ = false;

  /// State buffers exposed to ros2_control.
  std::vector<double> hw_position_states_;
  /// Command buffers exposed to ros2_control.
  std::vector<double> hw_position_commands_;

  /// Home offsets for each joint (in radians).
  const double home_offsets_[4] = {0.0, 0.0, 0.0, 0.0};
  /// Minimum software limits for each joint (in radians).
  double limit_min_[4] = {-1.97, -1.44, -1.41, -100000.0};
  /// Maximum software limits for each joint (in radians).
  double limit_max_[4] = {1.95, 1.46, 1.43, 100000.0};

  /// Constants for encoder scaling (Faulhaber 3216 BX4 + 196:1 gear + 1.25 external reduction).
  std::vector<double> counts_per_rev_ = {-4014080.0, -4014080.0, -4014080.0, 3876.0};

  /// Byte offsets discovered from each drive's assigned PDO maps.
  uint32_t rx_controlword_offset_[4] = {0, 0, 0, 0};
  uint32_t rx_target_position_offset_[4] = {2, 2, 2, 2};
  uint32_t tx_actual_position_offset_[4] = {4, 4, 4, 4};

  /// Last target (encoder counts) streamed to each drive's RxPDO in CSP mode.
  int32_t last_target_counts_[4] = {0, 0, 0, 0};

  /// Expected process-data working counter; a lower value means a slave has
  /// silently fallen back to SAFE_OP and is rejecting our outputs.
  int expected_wkc_ = 0;

  /**
   * @brief Writes a 16-bit controlword to a specific slave via SDO.
   * @param slave The slave index (1-based).
   * @param value The controlword value to write.
   */
  void write_controlword(uint16_t slave, uint16_t value);

  /**
   * @brief Reads a 16-bit statusword from a specific slave via SDO.
   * @param slave The slave index (1-based).
   * @return The read statusword.
   */
  uint16_t read_statusword(uint16_t slave);

  /**
   * @brief Reads the digital inputs state from a specific slave via SDO.
   * @param slave The slave index (1-based).
   * @return The state of the digital inputs.
   */
  uint32_t read_digital_inputs(uint16_t slave);

  /**
   * @brief Reads the actual motor position from a specific slave via SDO.
   * @param slave The slave index (1-based).
   * @return The raw encoder counts.
   */
  int32_t read_actual_position(uint16_t slave);

  /// Background thread dedicated to EtherCAT SDO communication.
  std::thread sdo_thread_;
  /// Atomic flag to signal the SDO thread to stop.
  std::atomic<bool> stop_sdo_thread_{false};
  /// Atomic array holding the latest read positions from the hardware.
  std::atomic<double> current_pos_[4];
  /// Atomic array holding the latest target positions commanded by the controller.
  std::atomic<double> target_pos_[4];
  
  /**
   * @brief Background worker function that continuously polls and updates the EtherCAT slaves.
   * @details This function runs independently of the `ros2_control` real-time thread to
   * prevent SDO network jitter from causing overruns.
   */
  void sdo_worker();
};

}  // namespace rascl_hardware_interface

#endif  // RASCL_HARDWARE_INTERFACE__RASCL_HARDWARE_INTERFACE_HPP_
