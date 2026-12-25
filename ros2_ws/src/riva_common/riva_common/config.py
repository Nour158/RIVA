"""Small helpers to build typed parameter dataclasses from YAML/dict data.

Unknown keys raise an error, so a typo in a YAML file is caught instead of
silently falling back to a default.
"""
from __future__ import annotations

import dataclasses
from typing import Any, Mapping, TypeVar

T = TypeVar("T")


def from_dict(cls: type[T], data: Mapping[str, Any] | None) -> T:
    """Create dataclass ``cls`` from a mapping, rejecting unknown keys."""
    if data is None:
        return cls()  # type: ignore[call-arg]
    names = {f.name for f in dataclasses.fields(cls)}  # type: ignore[arg-type]
    unknown = set(data) - names
    if unknown:
        raise KeyError(f"unknown parameter(s) for {cls.__name__}: {sorted(unknown)}")
    return cls(**dict(data))  # type: ignore[call-arg]


def load_yaml_section(path: str, *keys: str) -> dict[str, Any]:
    """Load a YAML file and return the nested section named by ``keys``.

    ROS 2 parameter files (``node: ros__parameters: {...}``) are accepted: if
    the first key is missing at top level, ``ros__parameters`` levels are
    searched too.
    """
    import yaml  # local import: only needed when reading files

    with open(path, encoding="utf-8") as fh:
        data: Any = yaml.safe_load(fh) or {}
    for key in keys:
        if isinstance(data, dict) and key in data:
            data = data[key]
        elif isinstance(data, dict) and "ros__parameters" in data and key in data["ros__parameters"]:
            data = data["ros__parameters"][key]
        else:
            raise KeyError(f"section {'/'.join(keys)} not found in {path}")
    return dict(data)
