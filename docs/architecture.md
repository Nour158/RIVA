# RIVA Team A software architecture

```mermaid
flowchart LR
  subgraph SRC["Sensor sources (one at a time)"]
    GZ["Gazebo Harmonic<br/>riva_description pond.sdf"]
    LITE["riva_sim_lite<br/>3-DOF Fossen + mock sensors"]
    HW["Real GNSS + IMU<br/>(hardware phase)"]
  end
  GNSS[/"/gnss/fix"/]
  IMU[/"/imu/data"/]
  SRC --> GNSS & IMU

  subgraph P1["P1 riva_localization"]
    LOC["localization_node<br/>checks → 6-state EKF → health"]
    EVAL["evaluator_node<br/>(sim only)"]
  end
  GNSS --> LOC
  IMU --> LOC
  LOC -->|/riva/localization/pose<br/>/riva/localization/status| NAV
  LOC --> CTRL

  subgraph P2["P2 riva_navigation"]
    NAV["navigation_node<br/>ILOS · coverage · geofence ·<br/>obstacles + A* · return home"]
  end
  GOAL[/"/riva/navigation/goal"/] --> NAV
  OBS[/"/riva/perception/obstacles<br/>/riva/vision/target"/] --> NAV
  BAT[/"/riva/battery"/] --> NAV
  NAV -->|/riva/navigation/guidance| CTRL

  subgraph P3["P3 riva_control"]
    CTRL["motion_controller_node<br/>heading PID · speed FF · mixer"]
    MAN["manual_input_node"]
    HB["heartbeat_node<br/>(supervisor stand-in)"]
    ARB["safety_arbiter_node<br/>ESTOP > MANUAL > AUTO > NEUTRAL"]
  end
  CTRL -->|/riva/control/motor_request| ARB
  MAN -->|/riva/manual/motor_request| ARB
  HB -->|/riva/heartbeat| ARB
  ESTOP[/"/riva/safety/estop"/] --> ARB
  ARB ==>|/riva/actuators/command<br/>ONLY publisher| OUT

  subgraph OUT["Actuator side"]
    BR["riva_bridge/gz_actuator_bridge → N"]
    MCU["ESP32-S3 firmware (P5)<br/>0.5 s watchdog → ESC µs"]
    LITE2["riva_sim_lite thruster model"]
  end

  TRUTH[/"/riva/sim/ground_truth/odom"/] -.evaluation only.-> EVAL
  GZ -.-> TRUTH
  LITE -.-> TRUTH
```

## Design rules

1. **ROS-independent cores.** Every algorithm is a plain Python class with no rclpy import (`ekf.py`, `navigator.py`,
   `motion_controller.py`, `safety_arbiter.py`, …). The ROS nodes only convert messages and call the core. The same code
   therefore runs in pytest, in the lite closed loop, in ROS with the lite simulator, and in ROS with Gazebo.
2. **One writer per actuator.** Only the safety arbiter publishes `/riva/actuators/command`.
3. **Ground truth is quarantined.** It has its own topic name and only the evaluator and RViz subscribe to it.
4. **Fail to neutral.** Every consumer has its own timeout; the MCU has an independent watchdog.
5. **Deterministic.** Every random source takes a seed. Scenario runs are bit-for-bit repeatable (tested).

## Rates

| Loop | Rate | Where |
|---|---|---|
| Lite simulator physics | 100 Hz (RK4) | `riva_simulation/vessel.py` |
| IMU / GNSS mocks | 50 Hz / 5 Hz | `riva_simulation/sensors.py` |
| Localization output | 20 Hz (EKF predicts on every IMU sample) | P1 |
| Navigation | 10 Hz | P2 |
| Motion controller | 20 Hz | P3 |
| Safety arbiter | 50 Hz | P3 |

## Packages

| Package | Kind | Contents |
|---|---|---|
| `riva_description` | ament_cmake (Rev G, unchanged) | URDF/xacro, meshes, pond world, spawn launch |
| `riva_interfaces` | ament_cmake / rosidl | 13 message types |
| `riva_common` | ament_python | angles, polygon geometry, YAML → dataclass, ROS parameter helper |
| `riva_localization` | ament_python | geodesy, EKF, sensor checks, localizer, nodes |
| `riva_navigation` | ament_python | ILOS guidance, coverage, geofence, obstacle monitor, A*, return home, navigator, node, `send_goal` |
| `riva_control` | ament_python | PID, mixer/thrust/ESC maps, motion controller, safety arbiter, nodes |
| `riva_simulation` | ament_python | vessel model, sensor mocks, closed loop, scenarios, metrics, ROS lite-sim node |
| `riva_bridge` | ament_python | ActuatorCommand → Gazebo thrust/joint commands |
| `riva_bringup` | ament_cmake | launch files, YAML parameters, RViz config, Gazebo bridge YAML |
