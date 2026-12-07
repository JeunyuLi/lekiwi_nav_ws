"""Three-wheel kinematics for the simulated LeKiwi base.

Wheel order is left, back, right. Mount angles are radians([240, 0, 120] - 90).
Positive rad/s follows the URDF joint axis (0, 0, -1), which points outward along
the wheel radius. LeRobot's motor command uses the opposite sign; that wiring
stays in the real base node.
"""

import math

import numpy as np

WHEEL_RADIUS = 0.05
BASE_RADIUS = 0.125
MAX_WHEEL_RAW = 3000
MAX_WHEEL_RADPS = MAX_WHEEL_RAW * 2.0 * math.pi / 4096.0
_WHEEL_ANGLES = np.radians(np.array([240.0, 0.0, 120.0]) - 90.0)
# Negated relative to LeRobot so a positive value is the URDF joint rate.
_WHEEL_MATRIX = -np.array(
    [[math.cos(a), math.sin(a), BASE_RADIUS] for a in _WHEEL_ANGLES]
)
_WHEEL_MATRIX_INV = np.linalg.inv(_WHEEL_MATRIX)


def body_to_wheel_radps(vx, vy, wz):
    """Inverse kinematics. Returns left, back, right rad/s, scaled to the tick cap."""
    radps = _WHEEL_MATRIX.dot(np.array([vx, vy, wz], dtype=float)) / WHEEL_RADIUS
    peak = float(np.max(np.abs(radps)))
    if peak > MAX_WHEEL_RADPS:
        radps = radps * (MAX_WHEEL_RADPS / peak)
    return radps


def wheel_radps_to_body(radps):
    """Forward kinematics. Returns body vx, vy (m/s) and wz (rad/s)."""
    linear = np.asarray(radps, dtype=float) * WHEEL_RADIUS
    vx, vy, wz = _WHEEL_MATRIX_INV.dot(linear)
    return float(vx), float(vy), float(wz)
