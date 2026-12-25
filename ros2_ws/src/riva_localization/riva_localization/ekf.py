"""Planar Extended Kalman Filter for RIVA.

State vector  x = [px, py, vx, vy, psi, bg]
  px, py   position of base_link in the ENU map frame (m)
  vx, vy   velocity over ground in the map frame (m/s)
  psi      yaw of base_link (rad, ENU, CCW from east)
  bg       gyro z bias (rad/s)

Why this structure
  * Velocity is kept in the map frame and NOT tied to the heading. A boat in a
    current or turning moves sideways relative to its bow, so a unicycle model
    ("velocity along the heading") would be wrong.
  * Position and velocity are observed by GNSS; yaw is observed by the IMU's
    absolute orientation (magnetometer based on a BNO085). Heading is never
    taken from GNSS course, which is meaningless at low speed.
  * The gyro rate is used as a control input to propagate yaw, and its bias is
    estimated from the yaw measurements. Bias is only observable while yaw
    measurements arrive; during an IMU-orientation outage yaw drifts and the
    covariance grows, which the localizer reports.

Process model (dt step):
  p += v*dt ; v += w_a (random acceleration) ; psi += (gyro - bg)*dt ; bg += w_b
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from riva_common.angles import wrap_angle

IDX_PX, IDX_PY, IDX_VX, IDX_VY, IDX_PSI, IDX_BG = range(6)

# chi-square 99 % thresholds by measurement dimension
CHI2_99 = {1: 6.635, 2: 9.210}


@dataclass
class EkfNoise:
    """Process noise densities (continuous-time). Values are tuning choices."""

    accel_std_m_s2: float = 0.15       # unmodelled acceleration (thrust, waves, current changes)
    gyro_noise_std_rad_s: float = 0.01
    gyro_bias_walk_std: float = 1e-4   # rad/s per sqrt(s)


@dataclass
class UpdateResult:
    """Outcome of one measurement update."""

    accepted: bool
    nis: float            # normalised innovation squared
    innovation: np.ndarray


class PlanarEkf:
    """Six-state EKF described in the module docstring."""

    def __init__(self, noise: EkfNoise | None = None) -> None:
        self.noise = noise or EkfNoise()
        self.x = np.zeros(6)
        self.P = np.diag([1e6, 1e6, 1e2, 1e2, 10.0, 1e-2])
        self.position_initialized = False
        self.heading_initialized = False

    # ------------------------------------------------------------------ init
    def initialize_position(self, px: float, py: float, var_m2: float) -> None:
        """Set position from a first fix; velocity starts at 0 with wide variance."""
        self.x[IDX_PX], self.x[IDX_PY] = px, py
        self.x[IDX_VX] = self.x[IDX_VY] = 0.0
        self._decouple([IDX_PX, IDX_PY, IDX_VX, IDX_VY])
        self.P[IDX_PX, IDX_PX] = self.P[IDX_PY, IDX_PY] = var_m2
        self.P[IDX_VX, IDX_VX] = self.P[IDX_VY, IDX_VY] = 1.0
        self.position_initialized = True

    def initialize_heading(self, psi: float, var_rad2: float) -> None:
        """Set yaw from the first valid IMU orientation."""
        self.x[IDX_PSI] = wrap_angle(psi)
        self._decouple([IDX_PSI])
        self.P[IDX_PSI, IDX_PSI] = var_rad2
        self.heading_initialized = True

    def _decouple(self, idx: list[int]) -> None:
        for i in idx:
            self.P[i, :] = 0.0
            self.P[:, i] = 0.0

    # --------------------------------------------------------------- predict
    def predict(self, dt: float, gyro_z: float | None) -> None:
        """Propagate the state by ``dt`` seconds.

        ``gyro_z`` (rad/s) may be None when no fresh gyro sample is available;
        yaw is then held and its variance grows with an inflated noise.
        """
        if dt <= 0.0:
            return
        if dt > 1.0:
            raise ValueError(f"prediction step too long ({dt:.3f} s); split it or reinitialise")
        n = self.noise
        F = np.eye(6)
        F[IDX_PX, IDX_VX] = dt
        F[IDX_PY, IDX_VY] = dt
        if gyro_z is not None:
            F[IDX_PSI, IDX_BG] = -dt
            self.x[IDX_PSI] = wrap_angle(self.x[IDX_PSI] + (gyro_z - self.x[IDX_BG]) * dt)
            gyro_var = n.gyro_noise_std_rad_s ** 2
        else:
            gyro_var = (10.0 * n.gyro_noise_std_rad_s) ** 2
        self.x[IDX_PX] += self.x[IDX_VX] * dt
        self.x[IDX_PY] += self.x[IDX_VY] * dt

        qa = n.accel_std_m_s2 ** 2
        Q = np.zeros((6, 6))
        # white-noise-acceleration model per axis
        for p, v in ((IDX_PX, IDX_VX), (IDX_PY, IDX_VY)):
            Q[p, p] = qa * dt ** 3 / 3.0
            Q[p, v] = Q[v, p] = qa * dt ** 2 / 2.0
            Q[v, v] = qa * dt
        Q[IDX_PSI, IDX_PSI] = gyro_var * dt
        Q[IDX_BG, IDX_BG] = n.gyro_bias_walk_std ** 2 * dt
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    # ---------------------------------------------------------------- update
    def _update(self, z: np.ndarray, h: np.ndarray, H: np.ndarray, R: np.ndarray,
                gate: bool, angle_rows: tuple[int, ...] = ()) -> UpdateResult:
        y = z - h
        for r in angle_rows:
            y[r] = wrap_angle(float(y[r]))
        S = H @ self.P @ H.T + R
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return UpdateResult(False, math.inf, y)
        nis = float(y @ S_inv @ y)
        if gate and nis > CHI2_99[len(z)]:
            return UpdateResult(False, nis, y)
        K = self.P @ H.T @ S_inv
        self.x = self.x + K @ y
        self.x[IDX_PSI] = wrap_angle(self.x[IDX_PSI])
        I_KH = np.eye(6) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form: stays symmetric PSD
        return UpdateResult(True, nis, y)

    def update_position(self, px: float, py: float, R: np.ndarray, gate: bool = True) -> UpdateResult:
        """GNSS position measurement in the map frame (m), covariance R (2x2)."""
        H = np.zeros((2, 6))
        H[0, IDX_PX] = H[1, IDX_PY] = 1.0
        return self._update(np.array([px, py]), self.x[[IDX_PX, IDX_PY]], H, R, gate)

    def update_velocity(self, vx: float, vy: float, R: np.ndarray, gate: bool = True) -> UpdateResult:
        """GNSS velocity over ground in the map frame (m/s), covariance R (2x2)."""
        H = np.zeros((2, 6))
        H[0, IDX_VX] = H[1, IDX_VY] = 1.0
        return self._update(np.array([vx, vy]), self.x[[IDX_VX, IDX_VY]], H, R, gate)

    def update_yaw(self, psi: float, var_rad2: float, gate: bool = True) -> UpdateResult:
        """Absolute yaw (rad, ENU) from the IMU orientation."""
        H = np.zeros((1, 6))
        H[0, IDX_PSI] = 1.0
        return self._update(np.array([psi]), np.array([self.x[IDX_PSI]]), H,
                            np.array([[var_rad2]]), gate, angle_rows=(0,))

    # --------------------------------------------------------------- queries
    def position_std(self) -> float:
        """Square root of the largest eigenvalue of the 2x2 position covariance."""
        return float(math.sqrt(max(np.linalg.eigvalsh(self.P[:2, :2]))))

    def heading_std(self) -> float:
        return float(math.sqrt(max(self.P[IDX_PSI, IDX_PSI], 0.0)))
