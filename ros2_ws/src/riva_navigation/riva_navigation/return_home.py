"""Return-to-home feasibility check.

RTH is only accepted when the robot can actually get home:
  * localization is OK (DEGRADED is accepted only if the position
    uncertainty is below ``max_position_std_m``),
  * propulsion reports healthy,
  * the battery holds enough energy for the trip plus a reserve.

Energy needed = (path length / speed) * average propulsion+hotel power
                * (1 + margin). The power figure is a configuration value;
the Rev G design estimate is a few hundred watts at cruise and must be
replaced by measured data (test V14) before it is trusted.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class ReturnHomeParams:
    max_position_std_m: float = 3.0
    return_speed_m_s: float = 0.3
    average_power_w: float = 240.0        # ESTIMATE (Rev G S1 profile ~242 W); replace with V14 data
    energy_margin: float = 0.5            # +50 % for current, detours and battery ageing
    reserve_wh: float = 30.0              # never plan to arrive below this
    home_tolerance_m: float = 2.0


@dataclass
class ReturnHomeDecision:
    accepted: bool
    reason: str
    energy_needed_wh: float
    distance_m: float


def evaluate_return_home(p: ReturnHomeParams, distance_m: float, localization_valid: bool,
                         localization_ok: bool, position_std_m: float, propulsion_ok: bool,
                         battery_remaining_wh: float) -> ReturnHomeDecision:
    """Decide whether a return-to-home request can be executed."""
    if not math.isfinite(distance_m) or distance_m < 0:
        return ReturnHomeDecision(False, "invalid distance to home", math.nan, distance_m)
    needed = distance_m / p.return_speed_m_s / 3600.0 * p.average_power_w * (1.0 + p.energy_margin)
    if not localization_valid:
        return ReturnHomeDecision(False, "localization not valid (INITIALIZING or LOST)", needed, distance_m)
    if not localization_ok and position_std_m > p.max_position_std_m:
        return ReturnHomeDecision(False, f"localization degraded: position std {position_std_m:.1f} m",
                                  needed, distance_m)
    if not propulsion_ok:
        return ReturnHomeDecision(False, "propulsion not healthy", needed, distance_m)
    if not math.isfinite(battery_remaining_wh):
        return ReturnHomeDecision(False, "battery state unknown", needed, distance_m)
    if battery_remaining_wh - needed < p.reserve_wh:
        return ReturnHomeDecision(False, f"insufficient energy: need {needed:.1f} Wh + {p.reserve_wh:.0f} Wh "
                                         f"reserve, have {battery_remaining_wh:.1f} Wh", needed, distance_m)
    return ReturnHomeDecision(True, "accepted", needed, distance_m)
