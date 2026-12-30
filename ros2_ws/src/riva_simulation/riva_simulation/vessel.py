"""Lightweight 3-DOF (surge, sway, yaw) vessel model: the Gazebo fallback.

Equations (Fossen, body frame, relative to the water):
    (m - X_udot) du/dt = T_l + T_r + X_u u_r + X_uu |u_r| u_r + m v r
    (m - Y_vdot) dv/dt =               Y_v v_r + Y_vv |v_r| v_r - m u r
    (Iz - N_rdot) dr/dt = (T_r - T_l) * y_t + N_r r + N_rr |r| r
where u_r, v_r are velocities relative to the current. Hydrodynamic and
added-mass values are the Rev G ESTIMATES from riva_description
(config/simulation_params.yaml and the xacro Hydrodynamics block); mass
and yaw inertia come from the URDF (35.137 kg, Izz about the CG 13.28 kg m2).

The "true" thruster in this plant deliberately differs from the controller's
ThrustMap (nonlinear curve, first-order lag, asymmetric reverse), so the
controller is tested against a plant it does not know exactly.

This model is an ENGINEERING ESTIMATE. Its results show that the software
logic works; they are not predictions of real speed, turning or stopping.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from riva_common.angles import wrap_angle


@dataclass
class VesselParams:
    mass_kg: float = 35.137              # URDF default configuration (CALCULATED)
    payload_kg: float = 0.0
    iz_kg_m2: float = 13.28              # URDF, about the CG (CALCULATED)
    x_udot: float = -1.9                 # added mass (ESTIMATED)
    y_vdot: float = -58.0
    n_rdot: float = -9.5
    x_u: float = -2.0                    # linear and quadratic damping (ESTIMATED)
    x_uu: float = -83.6                  # 13.37 N at 0.40 m/s with wings at 30 deg
    y_v: float = -10.0
    y_vv: float = -175.0
    n_r: float = -2.0
    n_rr: float = -13.8
    thruster_y_m: float = 0.38           # lateral arm of each thruster (URDF)
    # "true" thruster behaviour (unknown to the controller)
    max_forward_n: float = 15.7          # seller claim, 12 V
    reverse_ratio: float = 0.7           # ASSUMED
    deadband: float = 0.06
    curve_exponent: float = 1.3          # thrust ~ command^1.3: NOT the controller's linear map
    time_constant_s: float = 0.15        # ASSUMED
    thrust_scale: tuple[float, float] = (1.0, 1.0)  # per-side mismatch (left, right)


@dataclass
class CurrentModel:
    """Water current in the map frame (m/s), optionally slowly varying."""
    east: float = 0.0
    north: float = 0.0
    gust_amplitude: float = 0.0
    gust_period_s: float = 60.0

    def at(self, t: float) -> tuple[float, float]:
        k = 1.0 + self.gust_amplitude * math.sin(2 * math.pi * t / self.gust_period_s)
        return self.east * k, self.north * k


@dataclass
class VesselState:
    x: float = 0.0
    y: float = 0.0
    psi: float = 0.0
    u: float = 0.0          # surge over ground, body frame (m/s)
    v: float = 0.0          # sway over ground, body frame (m/s)
    r: float = 0.0          # yaw rate (rad/s)
    thrust_l: float = 0.0   # actual thrust after lag (N)
    thrust_r: float = 0.0


class Vessel:
    def __init__(self, params: VesselParams | None = None, current: CurrentModel | None = None,
                 state: VesselState | None = None) -> None:
        self.p = params or VesselParams()
        self.current = current or CurrentModel()
        self.s = state or VesselState()
        self.ext_yaw_moment = 0.0        # N m, for disturbance tests
        self.t = 0.0

    def true_thrust(self, cmd: float, side: int) -> float:
        """Static thrust curve of the simulated thruster for a normalised command."""
        p = self.p
        if not math.isfinite(cmd) or abs(cmd) <= p.deadband:
            return 0.0
        mag = ((abs(cmd) - p.deadband) / (1.0 - p.deadband)) ** p.curve_exponent
        t = p.max_forward_n * mag if cmd > 0 else -p.max_forward_n * p.reverse_ratio * mag
        return t * p.thrust_scale[side]

    def _deriv(self, st: np.ndarray, tl: float, tr: float, t: float) -> np.ndarray:
        p = self.p
        x, y, psi, u, v, r = st
        m = p.mass_kg + p.payload_kg
        ce, cn = self.current.at(t)
        c, s = math.cos(psi), math.sin(psi)
        uc = c * ce + s * cn            # current in body frame
        vc = -s * ce + c * cn
        ur, vr = u - uc, v - vc
        du = (tl + tr + p.x_u * ur + p.x_uu * abs(ur) * ur + m * v * r) / (m - p.x_udot)
        dv = (p.y_v * vr + p.y_vv * abs(vr) * vr - m * u * r) / (m - p.y_vdot)
        dr = ((tr - tl) * p.thruster_y_m + p.n_r * r + p.n_rr * abs(r) * r + self.ext_yaw_moment) \
            / (p.iz_kg_m2 - p.n_rdot)
        return np.array([c * u - s * v, s * u + c * v, r, du, dv, dr])

    def step(self, cmd_left: float, cmd_right: float, dt: float) -> VesselState:
        """Advance by ``dt`` (RK4) with normalised thruster commands."""
        p, st = self.p, self.s
        a = dt / (p.time_constant_s + dt) if p.time_constant_s > 0 else 1.0
        st.thrust_l += a * (self.true_thrust(cmd_left, 0) - st.thrust_l)
        st.thrust_r += a * (self.true_thrust(cmd_right, 1) - st.thrust_r)
        y0 = np.array([st.x, st.y, st.psi, st.u, st.v, st.r])
        t = self.t
        k1 = self._deriv(y0, st.thrust_l, st.thrust_r, t)
        k2 = self._deriv(y0 + 0.5 * dt * k1, st.thrust_l, st.thrust_r, t + dt / 2)
        k3 = self._deriv(y0 + 0.5 * dt * k2, st.thrust_l, st.thrust_r, t + dt / 2)
        k4 = self._deriv(y0 + dt * k3, st.thrust_l, st.thrust_r, t + dt)
        y1 = y0 + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        st.x, st.y, st.psi, st.u, st.v, st.r = (float(v) for v in y1)
        st.psi = wrap_angle(st.psi)
        self.t += dt
        return st

    def velocity_map(self) -> tuple[float, float]:
        st = self.s
        c, s = math.cos(st.psi), math.sin(st.psi)
        return c * st.u - s * st.v, s * st.u + c * st.v
