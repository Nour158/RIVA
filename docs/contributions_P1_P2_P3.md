# Team A work split and contribution record

Each member owns one package, reviews another, and must be able to explain every line of their own package in the
defence. Use Git branches `p1/...`, `p2/...`, `p3/...` off `feat/riva-team-a-sprint`, merge by pull request with one
review.

## P1: localization (`riva_localization`), reviews P3
| Owned | What to be ready to explain |
|---|---|
| `geodesy.py`, `ekf.py`, `sensor_checks.py`, `localizer.py`, `localization_node.py`, `evaluator_node.py`, 15 tests | why ENU; the 6 states; why the gyro is an input; the lever-arm Jacobian; χ² gating and the jump rule; INIT/OK/DEGRADED/LOST thresholds; why ground truth only feeds the evaluator |
| Next tasks | Gate 1 of the hardware checklist; `robot_localization` comparison on a rosbag; GNSS static log → noise values |

## P2: navigation (`riva_navigation`), reviews P1
| Owned | What to be ready to explain |
|---|---|
| `guidance.py`, `coverage.py`, `geofence.py`, `obstacles.py`, `astar.py`, `return_home.py`, `navigator.py`, `navigation_node.py`, `send_goal.py`, 20 tests | ILOS equations and why integral action is needed under current; waypoint acceptance; the 14 states and their order; geofence prediction and recovery speed; why the obstacle corridor uses the desired course; A* inflation; the return-home energy rule |
| Next tasks | perception-staleness slow mode (limitation 11); a geofence editor for the GUI; field geofence drawing |

## P3: control, safety and integration (`riva_control`, `riva_interfaces`, bringup), reviews P2
| Owned | What to be ready to explain |
|---|---|
| `pid.py`, `actuation.py`, `motion_controller.py`, `safety_arbiter.py`, all four nodes, `riva_interfaces`, `interface_contract.md`, 24 tests | the layer chain velocity → yaw → normalised → N → µs; derivative on measurement; anti-windup and integral zone; why there is no speed loop; yaw-priority mixing; arbiter priorities, heartbeat and latch; single-publisher rule |
| Next tasks | Gates 0, 2 and 4; ESC calibration; bollard data into `ThrustMap`; field gains |

## Shared
`riva_simulation` (vessel model, mocks, scenarios), `riva_bridge`, `riva_bringup`, `experiments/`, integration tests.
Every member runs `python3 -m pytest` before each pull request.

## What was produced in this sprint (with AI assistance)
The first versions of all packages, tests and documents in this branch were drafted with an AI assistant (Claude) acting
as mentor. Each member must review, run and be able to modify their package; this record should be updated with who
changed what after the review, and the use of AI disclosed according to the university's rules.
