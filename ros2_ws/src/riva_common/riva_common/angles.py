"""Angle helpers shared by localization, navigation and control.

Conventions (REP-103 / REP-105): yaw is measured in the ENU map frame,
counter-clockwise positive from +X (east), in radians, and is kept in
the half-open interval [-pi, pi).
"""
from __future__ import annotations

import math

TWO_PI = 2.0 * math.pi


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi).

    Raises ValueError for NaN or infinite input so that a bad value never
    silently becomes a valid-looking heading.
    """
    if not math.isfinite(angle):
        raise ValueError(f"angle must be finite, got {angle!r}")
    wrapped = math.fmod(angle + math.pi, TWO_PI)
    if wrapped < 0.0:
        wrapped += TWO_PI
    return wrapped - math.pi


def angle_difference(target: float, current: float) -> float:
    """Shortest signed rotation (rad) that takes ``current`` to ``target``.

    Positive means turn counter-clockwise (to the left).
    """
    return wrap_angle(target - current)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rotation about +Z) of a unit quaternion, in [-pi, pi).

    The quaternion is normalised first; a zero-length quaternion raises
    ValueError because it carries no orientation.
    """
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("quaternion has zero or invalid norm")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return wrap_angle(math.atan2(siny_cosp, cosy_cosp))


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    """Unit quaternion (x, y, z, w) for a pure rotation ``yaw`` about +Z."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def compass_to_enu_yaw(compass_heading_rad: float) -> float:
    """Convert a compass heading (0 = north, clockwise positive) to ENU yaw."""
    return wrap_angle(math.pi / 2.0 - compass_heading_rad)


def enu_yaw_to_compass(yaw: float) -> float:
    """Convert ENU yaw to a compass heading in [0, 2*pi)."""
    return (math.pi / 2.0 - yaw) % TWO_PI
