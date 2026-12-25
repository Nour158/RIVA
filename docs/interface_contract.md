# RIVA shared interface contract (Team A: P1 localization, P2 navigation, P3 control)

Status: **v0.1, frozen for the sprint.** Any change needs agreement from the owners of both ends and a version bump here.
Message definitions live in `ros2_ws/src/riva_interfaces/msg/`. All of this is checked by the Python core tests; the ROS
wiring is **UNVERIFIED** until `colcon build` and the commands in `docs/validation_plan.md` have been run on Jazzy.

## 1. Conventions (apply to every topic)

| Item | Rule |
|---|---|
| Units | SI only: m, s, rad, m/s, rad/s, N, N·m, W, Wh, V. Degrees appear only in logs and plots. |
| Frames | `map` = local ENU plane (x east, y north, z up), origin = datum. `base_link` = hull reference (x forward, y port, z up), REP-103/105. `odom` is not used: the GNSS-fused estimate is published directly in `map`. |
| Heading | Yaw ψ in `map`, counter-clockwise from east, wrapped to (−π, π]. Compass headings (clockwise from north) are converted once, in the localization node (`imu_yaw_is_ned`). |
| Time | `header.stamp` = time of the measurement, not the time of publication. `use_sim_time` in Gazebo. |
| Invalid numbers | A field that is unknown is `NaN` (never 0). A message that carries a validity flag must be checked before use. |
| QoS | Sensors: `qos_profile_sensor_data` (best effort). Everything else: reliable, depth 10. |
| Staleness | Each consumer enforces its own timeout from the table below and falls back to the documented safe behaviour. A publisher never "fills in" old data. |

## 2. Topic table

| Topic | Type | Publisher (owner) | Subscribers | Rate | Timeout and behaviour on invalid / stale data |
|---|---|---|---|---|---|
| `/gnss/fix` | sensor_msgs/NavSatFix | GNSS driver / Gazebo / `riva_sim_lite` | localization | 1–10 Hz (5 Hz in sim) | `status < 0` or NaN → rejected and counted. Nothing for 1.0 s → `DEGRADED`; uncertainty above 8 m → `LOST`. |
| `/imu/data` | sensor_msgs/Imu | IMU driver / Gazebo / `riva_sim_lite` | localization | 50–100 Hz | Non-finite values or orientation covariance[0] = −1 → yaw update skipped. Nothing for 0.2 s → `LOST` (no heading). |
| `/riva/localization/pose` | nav_msgs/Odometry (`map` → `base_link`) | P1 `riva_localization` | navigation, controller, evaluator, telemetry | 20 Hz | Pose covariance is the EKF covariance. Twist is in `base_link`; when velocity is not observable, the velocity covariance is 1e6. Consumers must read `/riva/localization/status` before trusting it. |
| `/riva/localization/status` | riva_interfaces/LocalizationStatus | P1 | navigation, controller, telemetry | 20 Hz | `state`: 0 INITIALIZING, 1 OK, 2 DEGRADED, 3 LOST, plus validity flags, std devs and rejected-fix count. Navigation treats a pose older than 0.5 s, or state INITIALIZING/LOST, as invalid → LOCALIZATION_HOLD (neutral). The controller goes neutral if yaw or gyro is older than 0.3 s. |
| `/riva/navigation/goal` | riva_interfaces/NavigationGoal | operator GUI, `send_goal` CLI, P4 mission | navigation | on event | Type 0 WAYPOINTS, 1 COVERAGE, 2 RETURN_HOME, 3 CANCEL, 4 TARGET_APPROACH. A goal whose points lie outside the geofence, or that has an empty or degenerate polygon, is **rejected** with a reason in the status message. It is never clipped silently. |
| `/riva/navigation/status` | riva_interfaces/NavigationStatus | P2 `riva_navigation` | mission, telemetry, GUI | 10 Hz | States 0–13 = `NavState` (IDLE … EMERGENCY). Contains the active waypoint index, cross-track error, boundary margin and a human-readable `reason`. |
| `/riva/navigation/guidance` | riva_interfaces/GuidanceCommand | P2 | P3 controller | 10 Hz | `mode` 0 IDLE, 1 HEADING (`heading_ref` rad + `speed_ref` m/s), 2 HOLD. Stale for 0.5 s → controller goes NEUTRAL. |
| `/riva/navigation/plan`, `/riva/navigation/markers` | nav_msgs/Path, visualization_msgs/MarkerArray | P2 | RViz | 1 Hz / 0.5 Hz | Display only. |
| `/riva/perception/obstacles` | riva_interfaces/ObstacleArray (`base_link`: range m, bearing rad, radius m) | P4 vision / `riva_sim_lite` | navigation | 5 Hz | Older than 1.0 s → treated as "no obstacles". **Known gap:** an absent perception node therefore looks like clear water; a perception heartbeat is listed in `known_limitations.md`. |
| `/riva/vision/target` | riva_interfaces/VisionTarget | P4 vision / `riva_sim_lite` | navigation | 5–15 Hz | `valid=false` or no detection for 1.0 s → TARGET_LOST; after the lost timeout the navigator resumes the previous task. |
| `/riva/cmd_vel` | geometry_msgs/Twist | external tools only (teleop tests) | P3 controller | ≤ 20 Hz | `linear.x` m/s, `angular.z` rad/s. Accepted only when `accept_cmd_vel=true`, as RATE mode. **The ESP32 must NOT subscribe to it** (see §4). |
| `/riva/control/motor_request` | riva_interfaces/MotorRequest | P3 motion controller | safety arbiter | 20 Hz | `left`/`right` normalised in [−1, 1] (forward-only boats: [0, 1]), `source = AUTO`. Stale for 0.5 s → arbiter ignores it. |
| `/riva/manual/cmd_vel` → `/riva/manual/motor_request` | Twist → MotorRequest | `manual_input_node` (P3) | safety arbiter | 20 Hz | Manual has priority over AUTO while fresh (0.5 s). |
| `/riva/heartbeat` | std_msgs/Header | supervisor / GUI (`heartbeat_node` stand-in) | safety arbiter | 5 Hz | AUTO is allowed only while the heartbeat is fresh (1.0 s). |
| `/riva/safety/estop` | std_msgs/Bool | GUI, physical E-stop relay monitor | safety arbiter | on event | `true` latches ESTOP. Reset with the `/riva/safety/reset` service (std_srvs/Trigger), accepted only when manual and auto inputs are neutral or stale. |
| **`/riva/actuators/command`** | riva_interfaces/ActuatorCommand | **safety arbiter ONLY** (P3) | MCU bridge (P5), `gz_actuator_bridge`, `riva_sim_lite` | 50 Hz | `left/right` normalised, `esc_us` (1100/1500/1900), `thrust_n_est` (model estimate, **not** measured), `source`, wing/conveyor fields (NaN = no change). If the MCU sees no message for 0.5 s it must output neutral on its own. |
| `/riva/actuators/status` | riva_interfaces/ActuatorStatus | MCU bridge (P5) / sim | arbiter, telemetry | 10–50 Hz | Echo of what was really applied plus the MCU watchdog state. |
| `/riva/safety/status` | riva_interfaces/SafetyStatus | safety arbiter | navigation, telemetry, GUI | 10 Hz | Active source, latched flag, ages of every input. |
| `/riva/battery` | sensor_msgs/BatteryState | power monitor (P5) / sim | navigation (return home) | 1 Hz | `percentage` NaN or negative → ignored. If no valid value was ever received, return-to-home is **rejected** (energy unknown) rather than assumed possible. |
| `/riva/sim/ground_truth/odom` | nav_msgs/Odometry | Gazebo OdometryPublisher / `riva_sim_lite` | **evaluator and RViz ONLY** | 50 Hz | Never an input to localization, navigation or control. |
| `/riva/localization/eval` | std_msgs/Float64MultiArray | evaluator | logging | 10 Hz | [t, ex, ey, e_pos, e_yaw]. Simulation only. |
| `/riva/mission/state`, `/riva/telemetry` | MissionState, Telemetry | P4 mission / P6 telemetry | GUI, logger | 1–2 Hz | Message types are defined and frozen; the publishers belong to Team B and are **not written in this sprint**. |

## 3. Layers of the command chain (no layer skips another)

```
NavigationGoal → [P2 navigator] → GuidanceCommand (ψ_ref rad, u_ref m/s)
  → [P3 motion controller] heading PID → yaw demand ∈ [−0.6, 0.6]
                           open-loop speed feed-forward → surge demand ∈ [0, 1]
                           yaw-priority mixer → MotorRequest (left/right normalised)
  → [P3 safety arbiter] priority ESTOP > MANUAL > AUTO(+heartbeat) > NEUTRAL, ramp limiter
                           → ActuatorCommand (normalised + ESC µs + estimated N)
  → [P5 MCU] or [gz_actuator_bridge] → ESC PWM / Gazebo cmd_thrust (N)
```

There is **no closed-loop speed control**: GNSS speed below about 0.3 m/s is too noisy to close a loop on, and there is no
water-speed sensor. Speed is open-loop through `SpeedFeedforward` (Fossen damping X_u, X_uu) and the thrust map. This is
deliberate and documented in `known_limitations.md`.

## 4. Conflicts with files in Rev G, and how they are resolved

| Rev G file | Conflict | Resolution |
|---|---|---|
| `riva_description/config/hardware_interface.yaml` | Has the ESP32 subscribe to `/riva/cmd_vel` and mix it into thrust. That makes a second motor controller that bypasses the arbiter. | The ESP32 subscribes **only** to `/riva/actuators/command` and keeps its own 0.5 s watchdog. The file is left untouched (it belongs to the description package); P5 must update the firmware contract. Listed in `audit.md`. |
| `riva_description/scripts/riva_teleop_mixer.py` | Publishes thrust directly to the Gazebo thrusters from `/cmd_vel`. | Not launched by `riva_bringup`. Manual driving goes through `manual_input_node` → arbiter. |
| `riva_description/config/ros_gz_bridge.yaml` | Publishes Gazebo ground truth as `/riva/odom`, which looks like a sensor. | `riva_bringup/config/ros_gz_bridge_riva.yaml` is an otherwise identical copy that publishes `/riva/sim/ground_truth/odom`. `riva_collection_sim.py` is remapped to it. |

## 5. Ownership

| Package | Owner | Reviewer |
|---|---|---|
| `riva_interfaces`, this document | P3 (integration lead) | P1, P2 |
| `riva_localization` | P1 | P3 |
| `riva_navigation` | P2 | P1 |
| `riva_control` (controller, arbiter, manual, heartbeat stand-in) | P3 | P2 |
| `riva_simulation`, `riva_bridge`, `riva_bringup` | shared; P3 merges | all |
| MCU firmware side of `/riva/actuators/command` | P5 (Team B) | P3 |
