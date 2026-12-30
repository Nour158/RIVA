# Changelog

## 0.3 (25 December 2026): Jaslim's updated P5
Simulation only. This completes the P5 part of review item 8. His code is used unmodified.

- P6 checks the new `sensor_quality`, `sensors_valid` and `conveyor_interlock` fields.
- An unusable critical sensor stops the mission and its name is shown. Before, P6 only saw lost communication.
- An unusable bin sensor ends collection and returns home, or stops if return is not permitted. Preflight fails without it.
- Dashboard: "No reading" for unusable values, an "Unusable sensors" line, and two new test switches.
- 9 tests added, and sensor failures added to the stress test.
- Still open: capture time from Andrew, and the decisions in `docs/TEAM_DECISIONS.md`.

## 0.2 (25 December 2026): independent review fixes
Simulation only. Architecture, states and allowed transitions are unchanged.

| Item | Change |
|---|---|
| 1 | COLLECT and approach motion need the target in the newest accepted frame. A bad, weak or stale frame holds the motors at once. Blind creep in COLLECT is limited to 4 s |
| 2 | Class list, box limits, track IDs and capture-time order are checked. Repeated capture times never count. Camera restarts are detected, logged and cancel an approach |
| 3 | `connected` or `heartbeat_ok` false while armed is a FAULT. Every P5 field and reply is validated; malformed messages stop the mission instead of crashing P6 |
| 4 | Safety is rechecked after each P5 response. Lost ACKs, damaged replies and old telemetry never confirm anything. A lost arm reply leads to disarm |
| 5 | 12.0 V minimum is enforced throughout RETURN. An unconfirmed SAFE_STOP becomes FAULT after 0.5 s, including without communication |
| 6 | An obstacle before the item is confirmed cancels the collection and stops conveyor and wings. After confirmation, clearing finishes without motion |
| 7 | `docs/TEAM_DECISIONS.md` lists 13 open decisions with owners. No teammate's code was changed |
| 8 | **Not done: Jaslim's updated notebook has not been received.** The capture-time proposal for Andrew is written but not agreed. V0.2 stays compatible |
| 9 | 42 regression tests added, and the stress test now includes lost replies, damaged telemetry, camera restarts, wrong classes and low battery |
| 10 | CSV event logs and scenario recordings now also say SIMULATION |

Also fixed while testing: the motors could run for one more step when an obstacle cancelled an approach, and an unconfirmed conveyor stop was not noticed.

**Behaviour to know about:** class names outside `allowed_labels` in `config.json` are now rejected. Add the trained model's class there.

## 0.1 (25 December 2026)
First version: mission manager, mocks, scenarios, replay, dashboard.
