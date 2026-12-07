"""STS3215 encoder helpers. Wheel kinematics stay in LeRobot."""

import math


def wrap_delta_ticks(prev: int, cur: int, resolution: int = 4096) -> int:
    """Shortest signed step from ``prev`` to ``cur`` on a wrapping counter.

    The result is in ``[-resolution/2, resolution/2)``.
    """
    half = resolution // 2
    delta = (int(cur) - int(prev)) % resolution
    if delta >= half:
        delta -= resolution
    return delta


def ticks_to_rad(ticks: float, resolution: int = 4096) -> float:
    """Convert encoder counts, or counts per second, to radians or rad/s."""
    return float(ticks) * (2.0 * math.pi) / resolution
