# P6 state transitions

![State diagram](state_diagram.png)

Solid: normal flow. Dashed: SAFE_STOP. Dotted: FAULT. The diagram is drawn from the `ALLOWED` table in `mission_manager.py`. Any transition not listed is refused and logged as `TRANSITION_REFUSED`.

## Order inside every 50 ms step
1. Read P5 status and renew the heartbeat.
2. Safety checks.
3. Operator commands, with a safety check after each one.
4. Current state behaviour.
5. Safety checks again.
6. Renew motor, conveyor and wing requests, with a safety check after each P5 response.

An E-stop therefore beats a manual request made in the same step, and a fault reported in one P5 response blocks the next request.

If P5 does not answer a step, P6 sends only a zero motor request, confirms nothing and advances no collection phase.

## Allowed transitions

| From | To |
|---|---|
| IDLE | PREFLIGHT, FAULT |
| PREFLIGHT | IDLE, SEARCH, FAULT |
| SEARCH | APPROACH, RETURN, MANUAL, SAFE_STOP, FAULT |
| APPROACH | SEARCH, COLLECT, RETURN, MANUAL, SAFE_STOP, FAULT |
| COLLECT | SEARCH, RETURN, MANUAL, SAFE_STOP, FAULT |
| RETURN | IDLE, MANUAL, SAFE_STOP, FAULT |
| MANUAL | SEARCH, SAFE_STOP, FAULT |
| SAFE_STOP | IDLE, FAULT |
| FAULT | IDLE |

## Each state

| State | Entry | While active | Exit | Timeout | Needs valid |
|---|---|---|---|---|---|
| IDLE | Power-up, completed return, operator reset, failed preflight | Disarmed, HOLD | Operator start | None | Nothing |
| PREFLIGHT | Operator start | Repeats 9 checks; never arms itself | Operator arm with all checks passing | 5 s for checks, 60 s waiting for arm: IDLE | P5, navigation, vision frames |
| SEARCH | Armed, resumed, item finished, or collection cancelled | Requests SEARCH; closes wings | Same target in 5 consecutive good frames: APPROACH | 5 s without usable frames: SAFE_STOP | P5, navigation, vision frames |
| APPROACH | Persistent target | Requests APPROACH and forwards image error. Motors are held unless the newest frame shows the target | Team A reports collection ready **and** the newest frame shows the target: COLLECT | Target lost 0.6 s, camera restart, obstacle, or 45 s: SEARCH | P5, navigation, fresh target |
| COLLECT | Collection ready | Open wings, confirm switches and locks, start conveyor, confirm running, creep forward, wait for intake signal, clear | Intake signal, then 0.5 s clearing: SEARCH. Obstacle before the signal: SEARCH, not counted | Wings 5 s or conveyor 1 s: SAFE_STOP. No intake signal in 12 s: SEARCH, not counted | P5, navigation |
| RETURN | Bin full, low battery or operator, and return permitted | Conveyor off, wings closing, requests RETURN | Home reached and P5 confirms disarm: IDLE | 180 s, or battery below 12.0 V: SAFE_STOP | P5, navigation |
| MANUAL | Operator, during an armed mission | Forwards 1 s operator movement requests to P5 | Operator resumes: SEARCH | Movement request expires after 1 s | P5 |
| SAFE_STOP | P6 decides to stop | HOLD, disarm, confirm neutral | Operator reset: IDLE | Neutral not confirmed in 0.5 s, for any reason including lost communication: FAULT | P5, for reset |
| FAULT | P5 fault, lost or invalid P5 telemetry, unexpected disarm | HOLD, repeats disarm until confirmed; logs `STOP_NOT_CONFIRMED` after 0.5 s | Operator reset accepted by P5: IDLE | None | P5, for reset |

SAFE_STOP and FAULT never exit by themselves. After a reset the operator must run preflight and arm again.

## Safety decisions

| Condition | Result |
|---|---|
| E-stop, leak, jam lockout, wing/lock or other P5 fault | P5 neutralizes and disarms; P6 enters FAULT |
| P5 silent for more than 0.5 s | FAULT |
| Any malformed P5 reply or telemetry field | FAULT at once |
| P5 reports `connected` or `heartbeat_ok` false while armed | FAULT |
| E-stop, leak or driver sensor active, even with no latched fault | FAULT |
| Output active while P5 is disarmed | FAULT |
| Any critical P5 sensor unusable or not updating | FAULT |
| Bin sensor unusable | RETURN if permitted, otherwise SAFE_STOP |
| Battery at or below 11.8 V | SAFE_STOP |
| Localization, navigation or propulsion lost | Return rejected, SAFE_STOP |
| Battery below 12.0 V during RETURN | SAFE_STOP |
| Conveyor stop not confirmed in 0.5 s | SAFE_STOP |
| Bin full, or battery at or below 12.4 V for 1 s | RETURN if permitted, otherwise SAFE_STOP |
| Obstacle | See below |
| Three P5 rejections in a row | SAFE_STOP |

## Obstacle policy
P6 holds position. Avoidance belongs to Team A.

| State | What P6 does |
|---|---|
| Every autonomous state | Motors held at once. Moving wings are stopped and do not move until the obstacle clears |
| SEARCH, RETURN | Wait; SAFE_STOP after 5 s |
| APPROACH | Cancel, go to SEARCH and wait there |
| COLLECT, item not yet confirmed | Stop conveyor and wings, do not count, go to SEARCH and wait there |
| COLLECT, item confirmed | Finish the 0.5 s clearing without moving, then SEARCH |
| Return requested while blocked | Return rejected, SAFE_STOP |
| MANUAL | The operator is responsible; P6 does not block manual requests |

**Return is permitted only when:** P5 telemetry is fresh, navigation and localization are valid, propulsion is available, no obstacle is reported, P5 is armed without faults, and the battery is at least 12.0 V. The voltage is checked continuously until home.

12.4 V and 11.8 V come from the Rev G `hardware_interface.yaml`. 12.0 V and all other values are simulation choices in `config.json`, to be tuned with measurements.

## Logged events
`STATE_TRANSITION`, `PREFLIGHT_PASSED/FAILED/LOST`, `TARGET_CONFIRMED/LOST`, `VISION_REJECTED`, `CAMERA_RESTART`, `NAV_REQUEST`, `WINGS_OPEN_REQUESTED`, `WINGS_LOCK_CONFIRMED`, `WINGS_CLOSE_REQUESTED`, `CONVEYOR_CONFIRMED`, `CONVEYOR_STATE`, `CONVEYOR_STOP_REQUESTED/CONFIRMED`, `WINGS_STOPPED`, `COLLECTION_CANCELLED`, `COLLECTION_CONFIRMED/IGNORED/UNCONFIRMED`, `RETURN_REJECTED`, `OBSTACLE_HOLD/CLEARED`, `SAFE_STOP_ENTERED`, `FAULT_ENTERED`, `NEUTRAL_CONFIRMED`, `STOP_NOT_CONFIRMED`, `OPERATOR_COMMAND/REFUSED`, `OPERATOR_ASSISTANCE_REQUESTED`, `P5_REJECTED`, `MISSION_COMPLETE`, `SIMULATION_INJECTION`.
