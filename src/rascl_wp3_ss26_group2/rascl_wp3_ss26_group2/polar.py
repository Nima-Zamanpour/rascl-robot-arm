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
        shoulder_scale: float = 1.0,
    ):
        self.origin = np.array([origin_x, origin_y], dtype=float)
        self.azimuth_offset = float(azimuth_offset)
        self.tangential = float(tangential)
        # Physical shoulder rotation per software radian. The shoulder drive
        # is configured with the same counts_per_rev as the other joints but
        # its transmission differs by exactly 5:4 (fitted 1.25024 on
        # 2026-07-28, RMS 1.9 mm vs 9.5 mm without it), so azimuth =
        # shoulder_scale * q1 + azimuth_offset.
        self.shoulder_scale = float(shoulder_scale)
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
        q1 = self._wrap(azimuth - self.azimuth_offset) / self.shoulder_scale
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
        azimuth = self.shoulder_scale * joints[0] + self.azimuth_offset
        angle = azimuth + math.atan2(self.tangential, radius)
        distance = math.hypot(radius, self.tangential)
        return self.origin + distance * np.array([math.cos(angle), math.sin(angle)])


# Empirical: ~4 rad of upperarm rotation per metre of fork height at the
# calibrated radii (0.06 m travel height -> ~0.24 rad).
LIFT_RADIANS_PER_METRE = 4.0


def lift_posture(kinematics, joints, dz: float) -> np.ndarray:
    """Posture approximately dz above the given one.

    Implemented as a pure upperarm rotation: negative q2 raises the fork on
    an upward arc from every calibrated posture, so the move can never gain
    a downward or base-ward component. The URDF jacobian was used here
    before and crashed the arm (2026-07-28: a +6 cm request from a pick
    posture folded the lowerarm by -0.8 rad and swept the fork into the
    base) -- the URDF geometry is too wrong even for relative moves. The
    exact height does not matter: travel only needs plate clearance.
    """
    joints = np.asarray(joints, dtype=float).copy()
    joints[1] -= LIFT_RADIANS_PER_METRE * float(dz)
    return kinematics.clamp_arm(joints)
