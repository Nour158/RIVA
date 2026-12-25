# Audit of the inputs: Rev G package and GitHub repo `Nour158/AQUA-V3`

Audit date: 2026-12-25. Method: read every file, run what can run without ROS (Python xacro + urdf_parser_py), compare
numbers between files. Nothing below was tested on ROS 2 or Gazebo.

## 1. GitHub repo (commit 02df879)

| Finding | Consequence |
|---|---|
| Contains only `README.md` and `assets/aqua-banner.svg`. No code. | Nothing to reuse or preserve except the README, which is kept and extended, not replaced. |
| The README plans `aqua_*` package names and a P1–P6 table, and mentions a Johnson bilge pump. | Package names follow the Rev G `riva_*` convention. The README gets a sprint section that explains the renaming. The bilge pump is not used for propulsion (BOM uses two ApisQueen U2 thrusters). |
| Work for this sprint is on branch `feat/riva-team-a-sprint`. `main` is untouched. | Merge by pull request after review. |

## 2. Rev G package, `riva_description`

| Item | Status | Evidence / action |
|---|---|---|
| xacro → URDF | Works offline | 24 links / 23 joints (default args), total mass 35.137 kg, CG (−0.044, 0.002, 0.268) m. |
| Reused as is | Yes | Copied byte for byte into `ros2_ws/src/riva_description`. No file changed. |
| Sensor frames | Used | imu_link (−0.46, 0, 0.3615), gnss_link (0.60, 0, 0.8125), camera (0.6425, 0, 0.77) pitched 30°, thrusters (−0.758, ±0.38, 0.105). |
| Gazebo world / spawn launch | **UNVERIFIED** | Never run. Spawn uses `-z -0.116`. |
| `config/ros_gz_bridge.yaml` | Conflict | Bridges Gazebo OdometryPublisher (perfect pose) as `/riva/odom`. Looks like a sensor; must not reach localization. Fixed by our copy with `/riva/sim/ground_truth/odom`. |
| `scripts/riva_collection_sim.py` | Reused, remapped | Subscribes `/riva/odom` (ground truth) for the collection animation. Acceptable in simulation only; remapped in `gazebo.launch.py`. |
| `scripts/riva_teleop_mixer.py` | Conflict | Second motor writer. Not launched. |
| `config/hardware_interface.yaml` | Conflict | ESP32 subscribes `/riva/cmd_vel`. Contract says ESP32 subscribes only `/riva/actuators/command`. P5 action. |
| `config/simulation_params.yaml` | Stale values | Camera pitch/FOV 10°/60° vs xacro 30°/45.2°; dry mass 32.917 kg vs 35.137 kg URDF. Added-mass and damping values reused, mass and inertia taken from the URDF. |
| Thruster plugin topic | **UNVERIFIED** | Gazebo docs give `/model/{model}/joint/{joint}/cmd_thrust`; the bridge YAML assumes model name `riva` from the spawn launch. Check with `gz topic -l` in the first run. |
| Gazebo IMU orientation | **UNVERIFIED** | Convention (ENU world vs. initial orientation) must be checked; `imu_yaw_offset_rad` exists for this. |
| `/joint_states` bridge type | Note | Uses `gz.msgs.Model`, which is right for the JointStatePublisher system. |

## 3. Rev G numbers that affect software

| Number | Effect on software |
|---|---|
| GNSS CEP50 2.5 m (BOM receiver class) | 0.5 m waypoint tolerance is only meaningful with ideal sensors. Realistic tolerance 2 m (`riva_lite.yaml`). RTK would be required for 0.5 m. |
| GNSS antenna 0.60 m ahead of base_link | Lever arm compensated in the EKF (`gnss_lever_arm_x`). Wrong sign moves the estimate by up to 1.2 m during turns. |
| Thrust 15.7 N forward (seller claim), about −11 N reverse (assumed) | Thrust map is **uncalibrated**. Bollard test needed (hardware checklist). |
| Endurance ≈ 85 min vs 90 min requirement | Return-to-home keeps a 30 Wh reserve. |
| Cost ≈ EGP 64,175 vs 60k target | No effect on software. |

## 4. What exists, what is tested, what is missing (after this sprint)

| Area | Exists | Tested how | Missing |
|---|---|---|---|
| Interfaces | 13 msgs | not built (no ROS here) | `colcon build` on Jazzy |
| Localization core | yes | 15 unit tests + 2 closed-loop scenarios | real-sensor logs, Gazebo run |
| Navigation core | yes | 20 unit tests + 8 scenarios | Gazebo run, field test |
| Control + safety core | yes | 24 unit tests + 4 scenarios | thrust calibration, hardware E-stop test |
| ROS node wrappers | yes | `py_compile` + lint only | **all runtime behaviour UNVERIFIED** |
| Launch files | yes | `py_compile` only | first launch |
| Mission manager, telemetry, vision | messages only | — | Team B |
