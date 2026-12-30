# RIVA Team A technical report: localization, navigation and control

Branch `feat/riva-team-a-sprint`. Every number in §6 was produced by `experiments/run_scenarios.py` in the **lite
simulator** (Python 3.13, seed-fixed) and can be regenerated with one command. No number in this report was measured on
water, and nothing in it was run in ROS 2 or Gazebo.

## 1. Scope and environment

Target: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12. The algorithms are pure Python (numpy only), so they also
run in pytest on any laptop. Each ROS node is a thin wrapper around one of these cores.

## 2. P1: localization (`riva_localization`)

**Frames.** WGS-84 → ECEF → ENU about a fixed datum (`geodesy.py`). With a 1 km working area the flat-earth error is
below 1 cm, so a full UTM projection is not needed.

**Filter.** 6-state planar EKF, x = [p_x, p_y, v_x, v_y, ψ, b_g] (`ekf.py`).
- Prediction: constant velocity with white-acceleration process noise; ψ̇ = ω_gyro − b_g (the gyro is a control input,
  not a measurement); random-walk gyro bias.
- Updates: GNSS position (2D), optional GNSS velocity (2D), IMU absolute yaw (1D). The GNSS position is shifted by the
  rotated lever arm r_ant = R(ψ)·[0.60, 0]ᵀ, with its Jacobian with respect to ψ.
- Joseph-form covariance update (stays symmetric positive definite).
- Innovation gating: Mahalanobis d² against χ² 99 % (9.210 in 2D, 6.635 in 1D). After 5 consecutive rejected fixes that
  agree with each other, the filter accepts a jump (antenna re-acquisition, multipath end) and inflates the covariance.

**Sensor checks** (`sensor_checks.py`): non-finite values, NavSatFix `status < 0`, timestamps going backwards or too far
in the future, rate monitoring, IMU orientation covariance −1 (no orientation).

**Health state** (`localizer.py`): INITIALIZING until the first valid fix and yaw; OK; DEGRADED when GNSS is older than
1.0 s or being rejected (dead reckoning), or heading σ > 0.15 rad; LOST when the IMU is older than 0.2 s, position
σ > 8 m or heading σ > 0.5 rad. Velocity is reported valid only after 2 s of healthy GNSS. The status message carries the
reason.

**Why not `robot_localization`.** It is the standard ROS choice and was evaluated. It was not used because: (a) the
`navsat_transform` + two-EKF setup hides the lever arm and gating behaviour the team must be able to explain in the
defence; (b) it has no notion of "health" that downstream code can act on; (c) its rejection thresholds are per-sensor
Mahalanobis limits without the jump-recovery logic needed for a cheap GNSS. A custom 6-state filter is about 250 lines and
fully unit-tested. For a comparison in the report, `robot_localization` can be run on the same rosbag (see
`validation_plan.md`, step 9).

**Why not Nav2.** Nav2 assumes a costmap from range sensors, a holonomic or differential base that can stop in place, and
a controller that tracks a path at low speed with good odometry. A catamaran drifts with current, cannot brake, and has
GNSS noise of metres. The navigation layer below is small and specific to these facts.

## 3. P2: navigation (`riva_navigation`)

**Guidance: integral line-of-sight (ILOS, Børhaug et al. 2008).** For the active segment with course α and cross-track
error e:

ψ_d = α + atan(−(e + κσ)/Δ),  σ̇ = Δe / (Δ² + (e + κσ)²)

Δ = 3 m look-ahead, κ = 0.4, |σ| ≤ 3 m. The integral term removes the steady cross-track offset that a constant current
causes; plain LOS left about 1 m offset under a 0.12 m/s current, which was enough to cross the geofence margin.

**Waypoint acceptance.** A waypoint is passed when the boat is inside the tolerance circle **or** (option
`pass_through_on_overshoot`) has crossed the perpendicular through the waypoint (remaining along-track distance < 0). Without the second rule a boat that misses by 0.6 m
circles forever. Speed is scheduled down inside a 3 m slow radius.

**Coverage.** Boustrophedon lawn-mower at a chosen sweep angle: scan lines `spacing` apart are clipped against the polygon
shrunk by a margin and joined in alternating directions. Every leg is checked against the polygon; a plan that would leave
a concave area is rejected. Spacing must not exceed the real collection swath.

**Geofence.** Polygon with a keep-in margin (2 m). Each step the predicted position 4 s ahead is checked. Outside the margin
the boat turns toward the nearest inside point with a recovery speed that increases with depth (0.2 m/s + 0.25 m/s per m,
max 0.45 m/s); a fixed low speed could not beat the current through the thruster dead band. When idle, the boat keeps
station inside the fence instead of drifting.

**Obstacles.** The corridor ahead (half beam 0.8 m + 0.5 m clearance) is checked along the **desired** course. Inside 8 m
the speed is reduced, inside 3 m the boat stops. If blocked for 10 s, an A* replan runs on an occupancy grid built from the
fence with inflated discs (8-connected, octile heuristic, line-of-sight pruning). A separate bow check enforces minimum
speed while the boat turns away. The stop has 0.5 m hysteresis so that range noise does not reset the blocked timer.

**Return home.** Accepted only if the position estimate is good (σ ≤ 3 m), propulsion is healthy and energy is enough:
E = P·d/v·(1 + margin) + reserve, with P = 240 W, v = 0.3 m/s, margin 50 %, reserve 30 Wh. Unknown energy → rejected.

**State machine.** 14 states (IDLE, NAVIGATING, COVERAGE, APPROACH_TARGET, TARGET_LOST, OBSTACLE_SLOW, OBSTACLE_STOP,
REPLANNING, GEOFENCE_HOLD, GEOFENCE_RECOVERY, LOCALIZATION_HOLD, RETURNING_HOME, COMPLETED/REJECTED, MANUAL/EMERGENCY).
Each step runs in a fixed priority order: manual → idle keep-in → localization hold → outside-fence recovery → task guidance
→ obstacle check → predicted-fence hold.

## 4. P3: control and safety (`riva_control`)

Layers, kept separate (no layer skips another):

| Layer | Input → output | Code |
|---|---|---|
| Heading | ψ_ref, ψ, r (gyro) → yaw demand ∈ [−0.6, 0.6] | `Pid` with derivative on measurement (−k_d·r), conditional-integration anti-windup, integral limit 0.3, integral zone ±15° |
| Speed | u_ref → surge demand ∈ [0, 1] | `SpeedFeedforward`: τ = X_u·u + X_uu·u·\|u\| (2.0, 83.6), divided by 2·15.7 N — **open loop** |
| Mixer | surge, yaw → left, right | yaw priority: if \|surge\| + \|yaw\| > 1, surge is reduced first; forward-only or reversible |
| Thrust | normalised → N (estimate) | `ThrustMap`: piecewise linear, 15.7 N / −11 N, 5 % dead band — **uncalibrated** |
| ESC | normalised → µs | `EscMap` 1100 / 1500 / 1900 µs |
| Arbiter | requests → final command | priority ESTOP > MANUAL > AUTO (needs heartbeat) > NEUTRAL; ramp limiter 0.8 /s up, 1.5 /s down; latched E-stop |

**Heading gains (SIMULATION gains).** k_p 1.2, k_i 0.2, k_d 2.0. The grid search in `experiments/tune_heading_gains.py`
found k_i = 0 best on its cost function; k_i = 0.2 with an integral zone is used because the disturbance scenario
(2.4 N·m yaw moment) needs integral action to remove the steady error. Gains must be re-tuned on water.

**No speed loop.** Closed-loop speed needs a velocity estimate that is better than the noise in the command. GNSS
velocity at 0.3 m/s is not good enough (σ of the same order), and there is no water-speed sensor. The feed-forward
therefore stays open loop, and the shortfall it produces is reported below.

## 5. Lite simulator (`riva_simulation`)

3-DOF (surge, sway, yaw) Fossen model: (M_RB + M_A)ν̇ + (C_RB + C_A)ν + D(ν)ν = τ, RK4 at 100 Hz. Mass 35.137 kg and
I_z = 13.28 kg·m² come from the URDF; added mass and damping come from `simulation_params.yaml`. Thrusters at y = ±0.38 m.
To keep the test honest, the "true" thruster curve differs from the controller's map: exponent 1.3, dead band 6 %,
first-order lag 0.15 s. Constant or time-varying current. GNSS mock: σ = 2.12 m per axis (CEP50 2.5 m) plus a
Gauss-Markov bias (0.8 m, 60 s). IMU mock: yaw noise 0.02 rad, slowly wandering yaw bias (0.03 rad), gyro bias 0.005 rad/s.
The localization node only ever sees these mocks; ground truth goes only to the metrics.

Plant sanity values (not water measurements): full forward 0.60 m/s; command 0.56 → 0.395 m/s; coast from 0.4 m/s
1.26 m; pivot rate 0.456 rad/s.

## 6. Results (lite simulator, see `results/lite_sim/SUMMARY.md`)

| Proposed acceptance target | Result in the lite sim | Status |
|---|---|---|
| 5-waypoint mission, 0.5 m tolerance, ideal sensors | closest approaches 0.02 / 0.08 / 0.11 / 0.05 / 0.26 m (truth) | met in sim |
| Same mission, realistic GNSS | needs 2 m tolerance: 0.43 / 0.88 / 0.64 / 1.08 / 1.63 m; position RMSE 0.72 m | 0.5 m **not achievable** with this GNSS |
| Steady heading error < 5° | ≤ 0.2° on all four steps; overshoot 2.2–3.0°; settling 2.9–8.5 s | met in sim |
| Heading under disturbance | max 11.9° during a 2.4 N·m pulse; 0.7° late in the pulse | met in sim |
| No boundary violation | geofence scenario min true margin 0.85 m (inside the 2 m keep-in band, never outside the fence) | met in sim, buffer entered |
| Neutral after command timeout | 0.5 s (auto), 1.0 s (heartbeat); E-stop and manual take over within one cycle; E-stop latched | met in sim |
| Repeatability | identical arrays on two runs with the same seed (test) | met |
| Obstacle | min clearance to obstacle surface 1.60 m, one A* replan | met in sim |
| GNSS dropout 30 s | OK 171 s, DEGRADED 19.3 s, LOST 9.8 s, RMSE 2.55 m | dead reckoning lasts ≈ 20 s |
| IMU failure | LOST after the timeout → LOCALIZATION_HOLD (neutral) | safe stop |
| Return home | accepted with enough energy; rejected at 12.4 Wh (needs 10.6 + 30 Wh) | met in sim |
| Speed tracking | ≈ 0.36 m/s achieved for 0.40 m/s requested | **shortfall**: thrust map uncalibrated |

## 7. Verification

- `python3 -m pytest` → 68 passed (15 localization, 20 navigation, 24 control, 9 integration). Log in
  `results/test_output.txt`.
- `ruff` (pyflakes + bugbear subset) clean; every node and launch file compiles.
- ROS 2 build, launch and Gazebo: **not run** (no ROS installation available in the design environment). Exact steps in
  `validation_plan.md`.

## References

- T. I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, 2nd ed., Wiley, 2021.
- E. Børhaug, A. Pavlov, K. Y. Pettersen, "Integral LOS control for path following of underactuated marine surface vessels
  in the presence of constant ocean currents," IEEE CDC, 2008.
- Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001.
- REP-103 and REP-105 (ROS coordinate conventions).
