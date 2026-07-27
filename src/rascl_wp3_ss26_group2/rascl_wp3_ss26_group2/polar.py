"""Empirical polar targeting for the pickup plane.

The URDF's radial/vertical geometry disagrees with the physical arm at the
centimetre level (verified 2026-07-28: no rigid fork lever + plane transform
fits the calibration data in XY and height simultaneously). Targeting on the
pickup plane therefore uses the calibration measurements directly:

* the shoulder is a pure turntable, so plate azimuth = q1 + azimuth_offset
  plus a radius-dependent correction from the fork's tangential offset;
* radius <-> (q2, q3) comes from a measured posture table, interpolated;
* height is inherited from the table postures, which were all collected at
  the physical cube height -- no model z is involved anywhere.

The table postures MUST form a single consistent branch (monotone q2 and q3
versus radius); same-radius alternative branches must not be mixed in.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class PolarSolution:
    joints: np.ndarray
    radius: float
    azimuth: float


class PolarPlane:
    def __init__(
        self,
        origin_x: float,
        origin_y: float,
        azimuth_offset: float,
        tangential: float,
        table_radius,
        table_q2,
        table_q3,
        q1_min: float = -1.97,
        q1_max: float = 1.95,
    ):
        self.origin = np.array([origin_x, origin_y], dtype=float)
        self.azimuth_offset = float(azimuth_offset)
        self.tangential = float(tangential)
        radii = np.asarray(table_radius, dtype=float)
        if len(radii) < 2:
            raise ValueError('posture table needs at least two entries')
        order = np.argsort(radii)
        self.radii = radii[order]
        self.q2 = np.asarray(table_q2, dtype=float)[order]
        self.q3 = np.asarray(table_q3, dtype=float)[order]
        self.q1_min = float(q1_min)
        self.q1_max = float(q1_max)

    @property
    def radius_min(self) -> float:
        return float(self.radii[0])

    @property
    def radius_max(self) -> float:
        return float(self.radii[-1])

    @staticmethod
    def _wrap(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def solve(self, x: float, y: float):
        """Joint angles that put the fork on plate point (x, y) at cube height.

        Returns None when the point is outside the calibrated annulus or the
        shoulder range.
        """
        delta = np.array([x, y], dtype=float) - self.origin
        distance = float(np.hypot(delta[0], delta[1]))
        if distance <= abs(self.tangential):
            return None
        radius = math.sqrt(distance * distance - self.tangential * self.tangential)
        # Small tolerance so measurement noise cannot reject a cube sitting
        # exactly on the calibrated boundary; the radius is then clamped back
        # into the table range.
        edge_tolerance = 0.005
        if not (self.radius_min - edge_tolerance
                <= radius <= self.radius_max + edge_tolerance):
            return None
        radius = float(np.clip(radius, self.radius_min, self.radius_max))
        azimuth = math.atan2(delta[1], delta[0]) - math.atan2(self.tangential, radius)
        q1 = self._wrap(azimuth - self.azimuth_offset)
        if not (self.q1_min <= q1 <= self.q1_max):
            return None
        q2 = float(np.interp(radius, self.radii, self.q2))
        q3 = float(np.interp(radius, self.radii, self.q3))
        return PolarSolution(np.array([q1, q2, q3]), radius, azimuth)

    def forward(self, joints) -> np.ndarray:
        """Plate position for a pickup-plane posture (logging/verification)."""
        q3_table = self.q3
        radius = float(np.interp(joints[2], q3_table, self.radii)) \
            if q3_table[0] < q3_table[-1] else \
            float(np.interp(joints[2], q3_table[::-1], self.radii[::-1]))
        azimuth = joints[0] + self.azimuth_offset
        angle = azimuth + math.atan2(self.tangential, radius)
        distance = math.hypot(radius, self.tangential)
        return self.origin + distance * np.array([math.cos(angle), math.sin(angle)])


def lift_posture(kinematics, joints, dz: float) -> np.ndarray:
    """Posture dz above the given one, via the URDF jacobian.

    The URDF is not trusted for absolute positions, but a small RELATIVE
    vertical move only needs the jacobian direction, where its errors are a
    few percent -- millimetres on a 2 cm lift.
    """
    joints = np.asarray(joints, dtype=float)
    jacobian = kinematics.jacobian_position(joints)
    target = np.array([0.0, 0.0, float(dz)])
    step = jacobian.T @ np.linalg.solve(
        jacobian @ jacobian.T + 1e-6 * np.eye(3), target
    )
    return kinematics.clamp_arm(joints + step)
