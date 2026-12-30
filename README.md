<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/riva_logo_light.png">
  <img src="assets/riva_logo.png" alt="RIVA" width="350">
</picture>

# RIVA

### Autonomous Surface Water-Cleaning Robot

**Reviving the River.**

![ROS](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Python](https://img.shields.io/badge/Python-3.12-3776AB)
![Status](https://img.shields.io/badge/Stage-Simulation_Validation-00897B)
![Hardware](https://img.shields.io/badge/Hardware-Pending-yellow)

[Architecture](docs/architecture.md) ·
[Technical Report](docs/technical_report.md) ·
[Experiments](experiments/) ·
[Results](results/) ·
[Presentations](docs/presentations/)

</div>

---

## Overview

RIVA is a graduation project developing an autonomous surface
vehicle capable of detecting, approaching and collecting floating
waste from waterways.

The proposed platform combines a twin-hull structure, differential
propulsion, GNSS and IMU localization, computer vision, autonomous
navigation, collection wings and a central conveyor.

The current development phase focuses on software implementation,
simulation, subsystem verification and preparation for physical
prototype integration.

## System architecture

The following diagram represents the intended integrated system.
Some interfaces currently use simulated or mock components.

```mermaid
flowchart TD
    A[GNSS and IMU] --> B[EKF Localization]
    C[Camera] --> D[Computer Vision]
    D --> E[Mission Management]
    B --> F[Autonomous Navigation]
    E --> F
    F --> G[Motion Controller]
    G --> H[Safety Arbiter]
    I[Manual Control] --> H
    J[Emergency Stop and Heartbeat] --> H
    H --> K[Embedded Controller]
    K --> L[Differential Thrusters]
    K --> M[Wings and Conveyor]
    E --> N[Monitoring Dashboard]
```

## Software modules

| Module | Responsibility | Implementation |
|---|---|---|
| P1 | Localization and sensor fusion | [Localization](ros2_ws/src/riva_localization/) |
| P2 | Autonomous navigation and guidance | [Navigation](ros2_ws/src/riva_navigation/) |
| P3 | Motion control and ROS safety | [Control](ros2_ws/src/riva_control/) |
| P4 | Computer vision | [Vision](software/p4_vision/) |
| P5 | Embedded systems and safety | [Embedded](software/p5_embedded/) |
| P6 | Mission management and dashboard | [Mission](software/p6_mission/) |

### Shared ROS 2 infrastructure

| Package | Purpose |
|---|---|
| [riva_description](ros2_ws/src/riva_description/) | Robot model, meshes and Gazebo world |
| [riva_interfaces](ros2_ws/src/riva_interfaces/) | Custom ROS messages and interfaces |
| [riva_common](ros2_ws/src/riva_common/) | Shared utilities |
| [riva_simulation](ros2_ws/src/riva_simulation/) | Vessel dynamics and simulation |
| [riva_bridge](ros2_ws/src/riva_bridge/) | Communication and actuator interfaces |
| [riva_bringup](ros2_ws/src/riva_bringup/) | Launch files, configuration and RViz |

## Core algorithms

- Extended Kalman Filter for GNSS and IMU sensor fusion.
- Integral Line-of-Sight guidance.
- Autonomous waypoint navigation.
- PID heading control with anti-windup.
- Differential thrust allocation.
- Geofence monitoring.
- A* obstacle replanning implementation.
- Safety arbitration and heartbeat monitoring.
- Mission state management.

## Simulation and validation

### Gazebo navigation experiment

![RIVA autonomous navigation](results/gazebo/RIVA_route.png)

The simulated vessel completed a four-waypoint navigation mission
using the following target coordinates in metres.

| Waypoint | X | Y |
|---|---:|---:|
| 1 | 9 | 0 |
| 2 | 12 | 3 |
| 3 | 14 | 3 |
| 4 | 16 | 0 |

### Experimental results

| Experiment | Recorded outcome |
|---|---|
| ROS 2 workspace build | 9 packages built |
| Team A automated tests | 68 passed in the recorded sprint |
| Single-waypoint navigation | Completed |
| Four-waypoint navigation | Completed in repeated simulation runs |
| Geofence rejection | Verified |
| Moving software emergency stop | Verified |
| Supervisor heartbeat loss | Verified |
| Neutral ESC command | 1500 µs on both channels |
| Localization evaluation | 0.15 m position RMSE and 0.1° heading RMSE at 4,800 samples in one run |
| Collection wing movement | Observed in simulation |
| Conveyor roller movement | Observed in simulation |
| Autonomous debris capture | Pending successful validation |
| Physical water testing | Pending |

Navigation completion indicates that the navigator reached its
mission completion state. Individual waypoint accuracy and
post-mission drift require separate evaluation.

The reported localization metrics apply to a recorded simulation
run and include stationary samples.

### Test evidence

- [Gazebo validation](docs/gazebo_validation.md)
- [Navigation and emergency stop experiments](experiments/gazebo/navigation/)
- [Heartbeat protection experiment](experiments/gazebo/heartbeat/)
- [Collection experiment](experiments/gazebo/collection_v2/)
- [Gazebo results](results/gazebo/)
- [Lightweight simulator results](results/lite_sim/)
- [Mission management results](software/p6_mission/results/)

## Development environment

| Technology | Version / Purpose |
|---|---|
| Ubuntu | 24.04 LTS |
| ROS 2 | Jazzy |
| Gazebo | Harmonic |
| RViz2 | Robot visualization |
| Python | 3.12 |
| C++ | Embedded safety implementation |
| Streamlit | Mission dashboard |
| Colcon | ROS 2 workspace build |
| Pytest | Automated testing |
| Rosbag2 | Experimental data recording |

## Getting started

### Clone the repository

```bash
git clone https://github.com/Nour158/RIVA.git
cd RIVA
```

### Build the ROS 2 workspace

With ROS 2 Jazzy, Gazebo Harmonic and the required dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Run the ROS software tests

From the repository root, in a Python environment with the
development dependencies installed:

```bash
python3 -m pytest tests/
```

### Launch the mission dashboard

From the repository root:

```bash
cd software/p6_mission
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 -m streamlit run dashboard.py
```

The dashboard includes mock subsystem interfaces for development
and scenario testing.

## Repository structure

| Directory | Contents |
|---|---|
| [ros2_ws](ros2_ws/) | ROS 2 workspace and robot simulation |
| [software](software/) | Vision, embedded systems and mission management |
| [docs](docs/) | Engineering documentation |
| [experiments](experiments/) | Experimental scripts and scenarios |
| [results](results/) | Recorded validation evidence |
| [tests](tests/) | Integration tests |
| [assets](assets/) | Project branding and visual assets |

## Technical documentation

| Document | Description |
|---|---|
| [System architecture](docs/architecture.md) | Software architecture and responsibilities |
| [Interface contract](docs/interface_contract.md) | Communication interfaces |
| [Technical report](docs/technical_report.md) | Engineering implementation |
| [Validation plan](docs/validation_plan.md) | Verification and validation strategy |
| [Known limitations](docs/known_limitations.md) | Outstanding engineering limitations |
| [Hardware integration](docs/hardware_integration_checklist.md) | Physical prototype preparation |
| [Academic discussion](docs/academic_discussion.md) | Technical discussion preparation |
| [Presentations](docs/presentations/) | Project presentation materials |

## Safety architecture

The ROS safety arbiter prioritizes commands in the following order.

1. Emergency stop.
2. Manual control.
3. Autonomous control with valid supervision.
4. Neutral output.

Simulation experiments verified neutral propulsion commands during
software emergency stop and supervisor heartbeat loss.

Physical emergency stop, actuator calibration and independent
hardware watchdog operation require prototype validation.

## Development roadmap

| Milestone | Status |
|---|---|
| ROS 2 system architecture | Implemented |
| Robot description and Gazebo model | Implemented |
| Localization and sensor fusion | Simulation tested |
| Autonomous waypoint navigation | Simulation tested |
| Motion control and safety arbitration | Simulation tested |
| Computer vision software | Repository available |
| Embedded safety software | Repository available |
| Mission management and dashboard | Repository available |
| End-to-end subsystem integration | In progress |
| Autonomous trash collection | In progress |
| Extended simulation stability | Under investigation |
| Physical prototype assembly | Pending |
| Hardware calibration | Pending |
| Controlled water trials | Pending |
| Real-world autonomous cleaning | Pending |

## Team contributions

| Contributor | Responsibilities |
|---|---|
| Mariam Eladawy | ROS 2 architecture, robot description, Gazebo simulation, system integration, cinematic visualization and technical presentation |
| Zeyna Nader | Localization, GNSS and IMU integration, Extended Kalman Filter and performance evaluation |
| Nourallah Ghonim | Autonomous navigation, LOS guidance, PID heading control, differential thrust, ROS safety arbitration and experiments |
| P4 team member | Computer vision and target detection |
| P5 team member | Embedded systems and hardware safety |
| P6 team member | Mission management, dashboard and scenario testing |

## Contribution workflow

- Use `main` for reviewed project submissions.
- Create feature branches for new development.
- Include tests and documentation with changes.
- Submit changes through pull requests.
- Preserve experimental evidence and document unresolved limitations.

---

<div align="center">

**RIVA — Reviving the River.**

Graduation Project · 2026–2027

</div>
