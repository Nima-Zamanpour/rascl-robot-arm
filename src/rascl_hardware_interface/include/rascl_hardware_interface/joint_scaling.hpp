#ifndef RASCL_HARDWARE_INTERFACE__JOINT_SCALING_HPP_
#define RASCL_HARDWARE_INTERFACE__JOINT_SCALING_HPP_

#include <cstddef>

namespace rascl_hardware_interface {

/// Encoder counts per software revolution, shared by the driver and the limit
/// calibration tool. Both MUST use the same values: limits are stored in
/// radians, so a different scale in either program silently moves them.
///
/// Arm joints: 4096 * 4 counts * 196:1 gear * 1.25 external reduction. The
/// sign makes positive joint angles match the URDF axes. On the shoulder the
/// physical rotation is 1.25x the software angle (see polar_shoulder_scale in
/// wp3.yaml); the calibration data was recorded in these units, so changing a
/// value here invalidates it.
inline constexpr double kCountsPerRev[4] = {-4014080.0, -4014080.0, -4014080.0, 3876.0};

}  // namespace rascl_hardware_interface

#endif  // RASCL_HARDWARE_INTERFACE__JOINT_SCALING_HPP_
