"""Pinocchio kinematics for the three-joint RASCL arm."""

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

try:
    import pinocchio as pin
except ImportError as exc:  # pragma: no cover - exercised by the environment check
    raise ImportError(
        'Pinocchio is required. Install python3-pinocchio in the ROS container.'
    ) from exc


ARM_JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')
GRIPPER_JOINT = 'gripper_shaft_joint'


@dataclass(frozen=True)
class IKResult:
    success: bool
    joints: np.ndarray
    position_error: float
    iterations: int


class RobotKinematics:
    """FK and damped least-squares position IK for the arm only.

    The full URDF is loaded so all fixed offsets and geometry remain authoritative,
    but the numerical solve changes only the three arm joints.

    Calibration model (parameters produced by tools/fit_calibration.py):

    * ``tool_offset`` is the fork contact point expressed in the BODY frame of
      ``tool_frame`` -- it rotates with the arm. A world-frame constant cannot
      model the fork lever: the fork tip sweeps a larger arc than gripper_base.
    * ``xy_transform`` (a plane rotation) and ``world_offset`` x/y map URDF
      world XY into the box-plate frame: ``xy_plate = R @ xy_urdf + t``.
    * ``world_offset`` z is a plain vertical shift: ``z_plate = z_urdf + tz``.
    """

    def __init__(
        self,
        urdf_path: str | Path,
        tool_frame: str = 'gripper_base',
        world_offset: Iterable[float] = (0.0, 0.0, 0.0),
        tool_offset: Iterable[float] = (0.0, 0.0, 0.0),
        xy_transform: Iterable[float] = (1.0, 0.0, 0.0, 1.0),
    ):
        self.urdf_path = str(urdf_path)
        self.model = pin.buildModelFromUrdf(self.urdf_path)
        self.data = self.model.createData()
        joint_ids = tuple(self.model.getJointId(name) for name in ARM_JOINTS)
        if any(joint_id == 0 for joint_id in joint_ids):
            raise ValueError(f'URDF is missing one of the arm joints: {ARM_JOINTS}')
        self.arm_q_indices = tuple(self.model.joints[joint_id].idx_q for joint_id in joint_ids)
        self.arm_v_indices = tuple(self.model.joints[joint_id].idx_v for joint_id in joint_ids)
        self.tool_frame = tool_frame
        self.tool_frame_id = self.model.getFrameId(tool_frame)
        if self.tool_frame_id >= len(self.model.frames):
            raise ValueError(f'Unknown tool frame: {tool_frame}')
        self.world_offset = np.asarray(tuple(world_offset), dtype=float)
        if self.world_offset.shape != (3,):
            raise ValueError('world_offset must contain three values')
        self.tool_offset = np.asarray(tuple(tool_offset), dtype=float)
        if self.tool_offset.shape != (3,):
            raise ValueError('tool_offset must contain three values')
        transform_values = np.asarray(tuple(xy_transform), dtype=float)
        if transform_values.shape != (4,):
            raise ValueError('xy_transform must contain four values')
        self.xy_transform = transform_values.reshape(2, 2)
        self.lower = np.array(
            [self.model.lowerPositionLimit[idx] for idx in self.arm_q_indices], dtype=float
        )
        self.upper = np.array(
            [self.model.upperPositionLimit[idx] for idx in self.arm_q_indices], dtype=float
        )

    def full_configuration(self, arm_joints: Iterable[float]) -> np.ndarray:
        values = np.asarray(tuple(arm_joints), dtype=float)
        if values.shape != (3,):
            raise ValueError('Expected three arm joint positions')
        q = pin.neutral(self.model)
        q[list(self.arm_q_indices)] = values
        return q

    def clamp_arm(self, arm_joints: Iterable[float]) -> np.ndarray:
        values = np.asarray(tuple(arm_joints), dtype=float)
        return np.minimum(np.maximum(values, self.lower), self.upper)

    def forward_position(self, arm_joints: Iterable[float]) -> np.ndarray:
        q = self.full_configuration(arm_joints)
        pin.framesForwardKinematics(self.model, self.data, q)
        placement = self.data.oMf[self.tool_frame_id]
        # Body-frame tool offset: the fork tip rotates with the gripper.
        tool_urdf = placement.rotation @ self.tool_offset + placement.translation
        position = np.empty(3)
        position[:2] = self.xy_transform @ tool_urdf[:2] + self.world_offset[:2]
        position[2] = tool_urdf[2] + self.world_offset[2]
        return position

    def jacobian_position(self, arm_joints: Iterable[float]) -> np.ndarray:
        q = self.full_configuration(arm_joints)
        pin.computeJointJacobians(self.model, self.data, q)
        pin.framesForwardKinematics(self.model, self.data, q)
        jacobian = pin.computeFrameJacobian(
            self.model, self.data, q, self.tool_frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        # Velocity of the offset point: v = v_frame + omega x (R @ tool_offset).
        lever = self.data.oMf[self.tool_frame_id].rotation @ self.tool_offset
        point_jacobian = jacobian[:3, :] - pin.skew(lever) @ jacobian[3:, :]
        arm_jacobian = point_jacobian[:, list(self.arm_v_indices)]
        arm_jacobian[:2, :] = self.xy_transform @ arm_jacobian[:2, :]
        return arm_jacobian

    def inverse_position(
        self,
        target: Iterable[float],
        seed: Iterable[float] | None = None,
        position_tolerance: float = 1e-4,
        max_iterations: int = 300,
        damping: float = 1e-4,
    ) -> IKResult:
        target_position = np.asarray(tuple(target), dtype=float)
        if target_position.shape != (3,):
            raise ValueError('Expected a three-dimensional target position')
        current = self.clamp_arm(seed if seed is not None else np.zeros(3))

        for iteration in range(1, max_iterations + 1):
            error = target_position - self.forward_position(current)
            if np.linalg.norm(error) <= position_tolerance:
                return IKResult(True, current, float(np.linalg.norm(error)), iteration)
            jacobian = self.jacobian_position(current)
            update = jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T + damping * np.eye(3), error
            )
            next_value = self.clamp_arm(current + update)
            if np.linalg.norm(next_value - current) < 1e-9:
                break
            current = next_value

        residual = float(np.linalg.norm(target_position - self.forward_position(current)))
        return IKResult(residual <= position_tolerance, current, residual, max_iterations)
