"""Expose dataclass fields as ROS 2 parameters (used by every node).

``declare_dataclass(node, "localizer", LocalizerParams())`` declares
``localizer.gnss_timeout_s`` etc. with the dataclass defaults, reads any
overrides from the YAML/launch file, and returns a filled dataclass.
Nested dataclasses become nested parameter names. Only scalar fields
(bool/int/float/str) and lists of numbers are exposed; anything else keeps
its default.

UNVERIFIED IN ROS: written against the rclpy Jazzy API but not executed in
the design environment (no ROS installation available).
"""
from __future__ import annotations

import dataclasses
import math
from typing import Any, TypeVar

T = TypeVar("T")
_SCALARS = (bool, int, float, str)


def declare_dataclass(node: Any, prefix: str, obj: T) -> T:
    values = {}
    for f in dataclasses.fields(obj):  # type: ignore[arg-type]
        cur = getattr(obj, f.name)
        name = f"{prefix}.{f.name}" if prefix else f.name
        if dataclasses.is_dataclass(cur):
            values[f.name] = declare_dataclass(node, name, cur)
        elif isinstance(cur, _SCALARS):
            default = cur
            if isinstance(cur, float) and not math.isfinite(cur):
                default = 1e9 if cur > 0 else -1e9      # ROS parameters cannot hold inf
            got = node.declare_parameter(name, default).value
            if isinstance(cur, float):
                got = float(got)
                if abs(got) >= 1e9:
                    got = math.copysign(math.inf, got)
            values[f.name] = got
        elif isinstance(cur, list) and all(isinstance(v, (int, float)) for v in cur) and cur:
            values[f.name] = [float(v) for v in node.declare_parameter(name, [float(v) for v in cur]).value]
        else:
            values[f.name] = cur
    return dataclasses.replace(obj, **values)  # type: ignore[type-var]


def stamp_to_sec(stamp: Any) -> float:
    """builtin_interfaces/Time -> float seconds."""
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)
