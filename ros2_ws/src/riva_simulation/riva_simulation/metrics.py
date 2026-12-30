"""Evaluation metrics computed from a ClosedLoop log (truth vs estimate vs command)."""
from __future__ import annotations

import math

import numpy as np

from riva_common.angles import wrap_angle


def rmse(a: np.ndarray) -> float:
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a ** 2))) if a.size else math.nan


def position_errors(L: dict[str, np.ndarray]) -> np.ndarray:
    return np.hypot(L["x"] - L["est_x"], L["y"] - L["est_y"])


def heading_errors(L: dict[str, np.ndarray]) -> np.ndarray:
    return np.array([wrap_angle(a - b) if np.isfinite(a) and np.isfinite(b) else math.nan
                     for a, b in zip(L["est_psi"], L["psi"])])


def step_response(t: np.ndarray, psi: np.ndarray, t0: float, t1: float, start: float, target: float,
                  band_rad: float = math.radians(5.0)) -> dict:
    """Overshoot and settling time of a heading step between t0 and t1 (truth heading).

    Overshoot: largest excursion past the target in the step direction, in deg.
    Settling: first time after which |error| stays within ``band_rad`` until t1.
    """
    m = (t >= t0) & (t < t1)
    tt, pp = t[m], psi[m]
    err = np.array([wrap_angle(target - p) for p in pp])
    step = wrap_angle(target - start)
    direction = math.copysign(1.0, step) if step != 0 else 1.0
    overshoot = max(0.0, float(np.max(-err * direction))) if err.size else math.nan
    outside = np.nonzero(np.abs(err) > band_rad)[0]
    if err.size == 0:
        settle = math.nan
    elif outside.size == 0:
        settle = 0.0
    elif outside[-1] == len(err) - 1:
        settle = math.nan             # never settled within the window
    else:
        settle = float(tt[outside[-1] + 1] - t0)
    tail = tt >= t1 - 5.0
    ss = float(np.mean(np.abs(err[tail]))) if np.any(tail) else math.nan
    return {"step_deg": math.degrees(step), "overshoot_deg": math.degrees(overshoot),
            "settling_time_s": settle, "steady_state_error_deg": math.degrees(ss)}


def min_distance_to_points(L: dict[str, np.ndarray], pts: list[tuple[float, float]]) -> list[float]:
    """Closest true approach to each waypoint (m)."""
    return [float(np.min(np.hypot(L["x"] - px, L["y"] - py))) for px, py in pts]
