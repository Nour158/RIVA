# RIVA P5 — Embedded systems & actuator safety (simulation)
Original P5 developer: [Jaslim (@jaslim11)](https://github.com/jaslim11). Jaslim approved publication of his contribution. Andrew Elkess prepared the repository handoff.

Updated 25 December 2026 for the RIVA discussion on 27 December. This package preserves the original P5 notebook architecture and all 40 original tests; it adds review regressions and safety improvements. The package runs in a host simulation without ROS or a physical MCU.

## Run
Python 3.10+; the controller and tests require only the Python standard library. From this directory:
```sh
python -m unittest discover -s tests
g++ -std=c++17 -Wall -Wextra -pedantic safety_gate.cpp -o safety_gate
./safety_gate
```
The C++ command needs a host compiler and is independent of Python; it is a starter, not ESP32 firmware. Optional notebook plot uses matplotlib. Open the [delivered notebook](notebooks/RIVA_P5_Embedded_Safety_Updated.ipynb) in Jupyter/Colab and Run All. The optional export defaults off and refuses to overwrite existing files.

## Package
- `core.py`: portable fake MCU, serial framing, simulation clock, config, sensor/actuator state machines.
- `tests/test_core.py`: 40 unchanged original tests plus 30 reviewer edge-case tests.
- `safety_gate.cpp`: original native host C++17 propulsion safety-gate starter.
- `config.json`: illustrative defaults corresponding to Config (every parameter unverified on hardware).
- `INTERFACE_SPEC.md`: P6, Team A, dashboard, command/ACK, sensor validity/freshness and fault contract.
- [Verification results](VERIFICATION.md): host Python and C++ checks.

## Independent review fixes
1. Strict finite numeric validation and JSON null for unusable telemetry; per-channel validity/quality/timestamp/age accompany the existing nested values. ACKs/status remain serializable during invalid inputs.
2. Safety booleans must be exactly bool; missing/invalid E-stop, leak, driver, either wing limit/lock and invalid/stale currents/voltage latch critical faults, disarm and neutralize all actuators. Explicit timestamped sensor samples age out; the legacy direct-assignment mock sampling remains available.
3. Invalid or stale bin sensor blocks conveyor start and stops running/recovery commands. It clears the stored lease and request. On recovery a new positive conveyor request is required. This is a conveyor-only interlock, not a critical propulsion fault by itself.
4. Deadlines have exclusive end: feedback processed at or after 1500 ms wing travel, 500 ms lock/unlock (from phase start) faults rather than advancing. Tests exercise before, at and after for both movement directions, locking and both unlock directions.
5. Malformed/oversized byte frames, invalid sensor values and non-byte transport input return safe framed responses rather than crashing. Critical faults require explicit reset and rearm; outputs never auto-resume after reset.

## Limitations
Only deterministic simulation was executed. Python state-machine logic does not prove physical safety; thresholds, currents, ESC mapping, timings and sensor freshness are unverified. The C++ starter is intentionally not a full firmware port. No hardware drivers, real serial port, ROS integration, P6 mission planner, Team A controller, or dashboard were implemented. P5 receives already normalized requests rather than doing perception, PID or mixing. Actual integration, hardware failure analysis, hardware watchdog and emergency isolation, measured response times, calibration, authentication and hardware-in-loop tests remain pending.
