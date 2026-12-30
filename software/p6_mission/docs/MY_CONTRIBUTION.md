# Mohanad: P6 contribution and discussion notes

## In one minute
P6 decides **what the robot should do next**. P4 reports what the camera sees, Team A moves the boat, and P5 protects the actuators. P6 connects them: it checks the information, chooses the mission state, sends high-level requests and records every decision. The dashboard shows this and lets the operator intervene.

## What P6 contains
- A nine-state mission manager with a fixed table of allowed transitions.
- A target filter for freshness, confidence and persistence.
- A P5 adapter that manages heartbeats, command renewal, ACKs and telemetry checks.
- A return-home decision that lists every blocking condition.
- Event logs, CSV export and exact replay.
- Automated tests, five scenarios and the Streamlit dashboard.

## What P6 does not contain
Object detection (Andrew), actuator safety (Jaslim), and navigation, PID or motor mixing (Team A). `mock_navigation.py` is only a simple stand-in for Team A.

## Suggested demo
1. `streamlit run dashboard.py`. Point out the SIMULATION MODE label, and say the pictures are renders from the CAD.
2. Turn on **Test tools**. Replay scenario A: detect, approach, open and lock wings, collect, resume.
3. Replay scenario D: GPS fails, return is rejected, SAFE_STOP.
4. Replay scenario E: emergency stop. Releasing the button does not restart the robot.
5. Show `results/test_results.txt`.

## Likely questions
**Why a state machine?** The behaviour is predictable. Every transition can be listed, tested and explained.

**How do you know an item was collected?** Only from explicit intake feedback. Alignment, box size, confidence or a running conveyor are not proof. That sensor is simulated today and is still needed on the robot.

**Why five frames?** One false detection should not move the robot. At the simulated 10 frames per second that takes about half a second. The number needs tuning with Andrew's real detector.

**What if the camera freezes or restarts?** P6 needs a new capture time on every frame. A frozen picture is rejected and the motors are held. After a restart P6 forgets the old target and starts counting again.

**What if a sensor breaks?** P5 marks the reading as unusable instead of sending a normal-looking value. For a critical sensor both P5 and P6 stop. If only the bin sensor fails, P6 stops collecting and returns home.

**What if P5's answer is lost?** P6 assumes the command failed. It sends zero motion, confirms nothing, and enters FAULT after half a second.

**What if P6 crashes?** P5 stops receiving heartbeats, its watchdog trips within one second, and it disarms. The communication-loss test shows this.

**Why not always return home after a fault?** Returning without localization, propulsion, communication or energy could be more dangerous than stopping.

**SAFE_STOP or FAULT?** SAFE_STOP is P6 choosing to stop. FAULT means P5 reported a fault or P6 can no longer trust P5's information. Both need an operator.

**Is it real?** The mission logic is real, tested code. The camera, boat, sensors and actuators around it are simulated. Nothing has run on hardware or ROS.

## Before you present
AI assistance was used to write this code. Follow your university's disclosure rules, and be ready to explain `mission_manager.py`: start with `ALLOWED`, `step()`, `_check_safety()` and `_run_collect()`.
