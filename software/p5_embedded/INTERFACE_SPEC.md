# RIVA P5 — Integration interface specification
**Protocol v1 (additive telemetry revision)** | 25 December 2026 | Simulation only

## Responsibility and integration boundary
P5 is a ROS-independent local actuator execution/safety gate. P6 supplies wing and conveyor requests from mission logic (e.g., collect, stop, return); Team A supplies already-mixed, normalized left/right propulsion commands. Neither can bypass P5 interlocks, leases, source arbitration or local limits. P5 does **not** run computer vision, mission planning, heading PID, or differential propulsion mixing. A future ROS adapter belongs outside P5. No repository, ROS installation, or physical device was changed for this revision.

## Request and response framing
One LF-terminated UTF-8 JSON frame, maximum 4096 bytes including LF. Envelope: exactly `payload` and `crc32` (8 lowercase hex digits). CRC32 is over compact, key-sorted UTF-8 JSON for payload (Python `json.dumps(sort_keys=True, separators=(",", ":"), allow_nan=False)` including default ASCII escaping). No NaN, Infinity, duplicate keys or invalid UTF-8. CRC is error detection, not authentication. Use `encode_frame` / `decode_frame` to avoid framing drift.

A request payload has exactly these fields:

| Field | Type | Meaning |
|---|---|---|
| version | integer 1 | Protocol version; booleans not integers |
| session | nonempty string, ≤64 chars | Current session (`FakeSerial.session`); never reuse old session |
| seq | integer 0..2^63−1 | Strictly increasing per session; duplicates/older rejected |
| timestamp_ms | nonnegative integer ms | Shared monotonic simulation clock |
| source | string | `system`, `autonomous`, `manual` |
| kind | string | See commands below |
| data | object | Exact fields for command |

### Commands
| kind | source | data | Behavior |
|---|---|---|---|
| heartbeat | system | {} | Refresh shared connection watchdog; does not arm |
| arm | system | {} | Requires current heartbeat and no latched critical faults; no previous output revived |
| disarm | system | {} | All outputs neutral/off |
| reset | system | {} | Only disarmed, current heartbeat, no active critical sensor faults and conveyor current below jam threshold; clears latched faults/retries; remains disarmed |
| set_mode | system | {"mode":"autonomous"} or {"mode":"manual"} | Mode change clears actuator requests; source must match mode |
| status | system | {} | Current ACK and MCU status; does not refresh heartbeat |
| propulsion | autonomous/manual | {"left":0.4,"right":-0.2} | Both normalized [-1,1], finite, no bool; locally clamped ±0.65 by default; negative supported only if configured |
| wings | autonomous/manual | {"action":"open"} / "close" / "stop" | Local bounded wing/lock sequence, independent individual motors; repeated requests never extend phase deadline |
| conveyor | autonomous/manual | {"speed":0.6} | Finite [0,1], no bool; zero stops; positive requires valid empty bin and (default) confirmed open+locked wings |

The source identifies authority only in this mock protocol. Production needs authenticated authorization; host claiming "manual" is not hardware override. A request with a valid header but rejected actuator action consumes its sequence. A valid status or heartbeat ACK can be accepted while faults are latched: accepted means the request was processed, not that actuators are safe to operate.

### ACK
Envelope payload keys: `version`, `kind` ("ack"), `session`, `timestamp_ms`, `seq` (request seq or null if unreadable), `accepted` (bool), `reason` (string), `status` (object). `accepted` is true exactly for reason "OK". Example **abbreviated** payload (actual status has additional fields):
```json
{"version":1,"kind":"ack","session":"sim-1","timestamp_ms":200,"seq":8,"accepted":false,"reason":"BIN_SENSOR_INVALID","status":{"armed":true,"faults":[],"conveyor_state":"STOPPED","conveyor_interlock":"BIN_SENSOR_INVALID"}}
```

## Timing and safety
All numbers below and every parameter in config.json are **unverified illustrative simulation parameters**, not measured hardware limits. Call `tick()` regularly, including when serial is silent. FakeSerial calls it before and after complete requests; actual scheduling is the caller's responsibility. The normal demo advances in 50 ms ticks. At the exact timeout boundary the deadline is exhausted.

| Parameter | Default | Contract |
|---|---:|---|
| Heartbeat watchdog | 1000 ms | Heartbeat age <1000 required; expiry disarms and latches WATCHDOG. Refresh at 100–200 ms in simulation; do not send at the boundary. |
| Propulsion lease | 400 ms | At ≥400 ms without accepted propulsion command, output goes neutral, armed state retained. Suggested update ≤100 ms. |
| Conveyor lease | 700 ms | At ≥700 ms without accepted conveyor command, stop and clear request. Suggested update ≤200 ms. |
| Sender request age | 500 ms | 0 ≤ age ≤500 accepted; future requests rejected. |
| Sensor freshness | 250 ms | Age strictly <250 required; at ≥250 stale. Timestamp must be nonnegative integer ≤ acquisition-time clock. |
| Unlock phase | 500 ms | Both unlocked confirmations must be evaluated before deadline. |
| Open/close motion | 1500 ms | Both target limits must be evaluated before deadline. |
| Lock phase | 500 ms | Both lock confirmations must be evaluated before deadline. |

Wing deadlines are phase-local **half-open intervals [start, deadline)**. Feedback processed at exactly the deadline or later cannot progress to a new phase, even if the reported switch/lock is true. Evaluation time, not a backdated sensor timestamp, determines whether feedback meets a phase deadline. A preceding critical sensor fault or watchdog may also stop the sequence before the deadline check. Expired phases shut down motion and latch timeout fault; no late automatic continuation. Regular execution and measured physical stopping latency are still needed on hardware.

Example: Team A sends left/right every 100 ms while system sends heartbeat every 100–200 ms. P6 refreshes conveyor request every 200 ms while collecting; one wing command starts a bounded local sequence; check ACK and status instead of assuming success. Stop by sending conveyor zero / wing stop / propulsion zero or disarm, as appropriate. A disconnect while armed latches COMM_LOSS; reconnect does not restore motion.

## Sensor model and dashboard telemetry
Status contains `version`, `timestamp_ms`, `source="fake_mcu"`, `quality="SIMULATED"`, `valid` (connection validity, legacy), `session`, `last_seq`, `connected`, `armed`, `heartbeat_ok`, `mode`, `faults`, `wing_state`, `conveyor_state`, `jam_retries`, `conveyor_interlock` (null or reason), `sensors` (nested values), `sensor_quality` (flat per-channel metadata), `sensors_valid` (all channels valid), `outputs` (actual simulated local outputs).

| Sensor channel | Unit/type | Criticality |
|---|---|---|
| estop, leak, driver_fault | strict bool | critical |
| battery_v | V, finite nonnegative numeric | critical |
| left_thruster_a, right_thruster_a, conveyor_a | A, finite nonnegative numeric | critical |
| left_wing.current_a, right_wing.current_a | A, finite nonnegative numeric | critical |
| left_wing.is_open, left_wing.is_closed, left_wing.locked | strict bool | critical |
| right_wing.is_open, right_wing.is_closed, right_wing.locked | strict bool | critical |
| bin_full | strict bool | conveyor-only interlock |

Each field has `sensor_quality[channel] = {"valid":false,"quality":"NON_FINITE","timestamp_ms":200,"age_ms":0}` (example). Quality codes: VALID, UNKNOWN (None), INVALID_TYPE, NON_FINITE (NaN/±Infinity or nonrepresentable numeric), OUT_OF_RANGE (negative measurement), DECLARED_INVALID (acquisition not explicitly valid), INVALID_TIMESTAMP (missing, malformed or future at acquisition), STALE. Invalid/stale sensor values are **JSON null**, not zero or false; timestamp/age are null where invalid. Finite numeric values are transmitted as floats in the stated units. Per-field validity indicates well-formed/fresh acquisition, not whether the measurement is safe (e.g. a valid low voltage is still critical). A valid bool must be precisely True or False, not 0/1, strings or None.

Simulation acquisition modes:
- Existing direct assignments to `mcu.s` are continuously sampled on each tick, using the current simulation timestamp. This preserves the original scenario and test API.
- For explicit sample freshness/quality use `mcu.set_sensor("estop", False, timestamp_ms=clock.now_ms, valid=True)`. Timestamp omitted means now. Explicit samples **do not auto-refresh**. Re-sample by calling set_sensor again. Future timestamps are invalid for that acquisition even when time catches up. Do not mix raw assignments with explicit acquisition on the same channel.
- `mcu.resume_simulated_sensor("estop")` returns that channel to tick-based mock sampling; it does not clear faults. Call tick immediately after injecting sensor changes; direct status() is a snapshot and does not execute the control loop.

Dashboard: poll `status` or use status inside every ACK, reject wrong/old session, check timestamp versus the shared clock and connection/heartbeat health, render null as "Unknown" or "Stale" with reason, show `faults` and `conveyor_interlock`, and display **outputs** rather than requested speeds as actual simulated actuator outputs. Do not treat `status.valid` or ACK accepted alone as sensor health. There is no asynchronous broadcast; request status periodically.

Outputs: left/right normalized, left_esc_mock/right_esc_mock illustrative integer mapping (neutral 0, full scale ±1000, local limit ±0.65); left_wing/right_wing −1 close, 0 stop, +1 open; left_lock/right_lock OFF/LOCK/UNLOCK; conveyor normalized, negative only in explicitly enabled reverse jam recovery. These are not device commands or PWM pulse widths.

## Fault and rejection behavior
Critical fault codes latch until explicit reset, then explicit arm plus new actuator command. All outputs go neutral/off, leases and stored requests clear, and the controller disarms.
- ESTOP, LEAK, DRIVER_FAULT: valid asserted critical inputs.
- BATTERY_CRITICAL: valid voltage ≤11.0 V; INVALID_BATTERY: unusable voltage (including NaN).
- INVALID_ESTOP, INVALID_LEAK, INVALID_DRIVER_FAULT: unusable critical boolean.
- INVALID_CURRENT: unusable current in any monitored channel.
- INVALID_WING_FEEDBACK: unusable wing limit/lock inputs.
- STALE_CRITICAL_SENSOR: additionally latched when critical channel quality is STALE.
- THRUSTER_OVERCURRENT ≥15 A, WING_OVERCURRENT ≥4 A, CONVEYOR_OVERCURRENT ≥7 A; all thresholds simulated.
- WING_SWITCH_CONFLICT, WING_LOCK_INCONSISTENT, WING_LOCK_LOST, WING_LOCK_DURING_MOTION, WING_OPEN_LOST.
- WING_UNLOCK_TIMEOUT, WING_MOTION_TIMEOUT, WING_LOCK_TIMEOUT.
- CONVEYOR_JAM_LOCKOUT: 3 A for 150 ms, up to two bounded 200 ms recovery attempts by default; reverse disabled unless configured.
- WATCHDOG, COMM_LOSS.

Conveyor-only interlocks: BIN_FULL, BIN_SENSOR_INVALID (including stale/unknown), WINGS_NOT_READY. They block positive conveyor requests and stop active conveyor, clearing stored request/lease/recovery timer. Propulsion may remain armed if no critical fault. Recovery requires a fresh positive command after interlock clears, never automatic resume. Status gives the current reason; interlock stops generate event log entries. JAM_LOCKOUT is a separate critical latch. Reset may be allowed with invalid bin sensor because it does not permit conveyor motion.

Typical ACK reasons: OK, FIELDS, VERSION, SESSION, SEQUENCE, TIMESTAMP, TYPES, SOURCE, MODE, DATA, RANGE, ACTION, UNKNOWN_COMMAND, FRAMING, MALFORMED, CRC, FRAME_TOO_LARGE, DUPLICATE_OR_OLD_SEQUENCE, STALE_OR_FUTURE, NOT_ARMED, MODE_REJECTED, FORWARD_ONLY, NO_HEARTBEAT, FAULT_LATCHED, FAULT_STILL_PRESENT, DISARM_FIRST, WING_BUSY, WING_FAULT, BIN_FULL, BIN_SENSOR_INVALID, WINGS_NOT_READY, JAM_LOCKOUT. Inspect reason and status; rejected requests do not refresh actuator leases. Invalid byte chunks produce FRAMING. Host-side Python encoder deliberately rejects objects that cannot form valid JSON rather than transmitting them.

## Python integration (standard library only)
Place P5-Embedded on Python's import path, or launch a script from that directory.
```python
from core import SimClock, FakeMCU, FakeSerial, Config, decode_frame
clock = SimClock()
mcu = FakeMCU(clock, Config())
link = FakeSerial(mcu)
assert link.send("heartbeat")["accepted"]
assert link.send("arm")["accepted"]
team_a = link.send("propulsion", {"left": 0.4, "right": 0.35}, "autonomous")
p6 = link.send("wings", {"action": "open"}, "autonomous")
print(team_a["status"]["outputs"], p6["status"]["wing_state"])
clock.advance(50)
mcu.tick()
# Simulate two limit switches (no physical I/O).
for side in ("left_wing", "right_wing"):
    mcu.set_sensor(side + ".is_closed", False)
    mcu.set_sensor(side + ".is_open", True)
mcu.tick()
for side in ("left_wing", "right_wing"):
    mcu.set_sensor(side + ".locked", True)
mcu.tick()
assert link.send("conveyor", {"speed": 0.6}, "autonomous")["accepted"]
# Keep explicit channels refreshed during longer simulations.
mcu.set_sensor("bin_full", None)
status = link.send("status")["status"]
assert status["outputs"]["conveyor"] == 0
assert status["conveyor_interlock"] == "BIN_SENSOR_INVALID"
link.send("disarm")
```
`FakeSerial.frame()` builds a request; `write(bytes)` supports fragmented and batched frames and returns a list of encoded ACKs. `send()` is a convenience for a complete request. `new_system(config=None)` returns (clock,mcu,link). No physical serial port is opened.

## Production gaps
This is an integration proposal, not operational firmware. Native C++ starter is a separate host-only propulsion/safety-gate example; it does not implement the Python telemetry, freshness, strict sensor validation, wing/conveyor state machines or wire protocol. Real C++ port, ESP32 GPIO/ADC and driver abstractions, physical isolation/interlocks, hardware watchdog, actual control-loop timing, clock synchronization/receiver leases, session nonce, authentication, sequence rollover, actual thresholds, limit/lock sensor and battery calibration, and HIL/bench validation are pending. No physical safety validation is claimed.
