# Decisions needed from the team

**Status: all open.** On 1, 2 and 4, Jaslim's updated P5 specification already matches the proposal, but the other owners have not confirmed. P6 has not changed anyone else's subsystem. "P6 today" is what the simulation does until the owners decide.

| # | Topic | Conflict | P6 today | Proposal | Who decides |
|---|---|---|---|---|---|
| 1 | Command ownership | Rev G lets several ROS topics command the ESP32. Jaslim's P5 accepts one session and one sequence | P6's adapter is the only sender | One sender on the Pi; everyone else sends requests to it | Jaslim, Team A, Mohanad |
| 2 | Motor mixing | Rev G: ESP32 mixes `/riva/cmd_vel`. P5 code: takes left and right values already mixed | Forwards Team A's left/right unchanged | Team A mixes, matching the team brief; Rev G file is updated | Team A, Jaslim |
| 3 | Link protocol | Rev G: micro-ROS. P5 code: JSON lines with CRC32 | Uses the P5 code | Pick one before hardware work | Jaslim, Team A |
| 4 | Conveyor units | Rev G: 0 to 0.15 m/s. P5 code: 0 to 1 | Sends 0.6, normalized | Keep normalized; P5 converts | Jaslim |
| 5 | Battery | Rev G: return 12.4 V, stop 11.8 V. P5 trips at 11.0 V. P5's default simulated battery is 12.4 V | Return 12.4, minimum for return 12.0, stop 11.8 | P6 uses Rev G values; P5 keeps a lower last-resort trip. Confirm with battery data | Jaslim, Mohanad |
| 6 | Leak | Rev G failure analysis: stop and return home. P5: disarms, so return is impossible | FAULT, call the operator | Keep the stop: safer with water near electronics. Update Rev G | Whole team |
| 7 | Clocks | P4 has no capture time. P5 stamps with its own clock. P6 assumes one shared clock | One simulated clock | Pi monotonic clock, in ms, for P4, P6 and Team A. P5 clock offset measured at connection and rechecked | Andrew, Jaslim, Team A |
| 8 | Frame time | P4 `source_frame_time_ms` is video position, and null for a live camera | Rejects frames without a time | Record the time directly after `cap.read()` returns, before detection, and send it with the frame. True exposure time is slightly earlier | Andrew |
| 9 | Camera restart | P4 sends no session ID | Detects the frame number going back | Add a `stream_id` that changes at every P4 start | Andrew |
| 10 | Classes | P4 can be run with any class names | Allows litter, bottle and the two mock names | Agree the final class list with the trained model | Andrew |
| 11 | Collection ready | One camera cannot give distance | Uses Team A's flag | Team A defines the sensor and distance | Team A |
| 12 | Collection feedback | No intake sensor in Rev G or P5 | Simulated sensor | Add a beam sensor at the conveyor, read by P5 | Jaslim, whole team |
| 13 | Obstacles | No agreed split of responsibility | Hold, then SAFE_STOP after 5 s | Team A avoids; P6 only holds and stops | Team A |

## Questions to send

**Andrew:** Can you add the capture time (8) and a `stream_id` (9) to the target message, and confirm the class names (10)? P6 already accepts your V0.2 fields unchanged.

**Jaslim:** Your update is integrated and unchanged. Can you confirm the link protocol (3), the battery limits (5), the clock (7) and an intake sensor input (12)?

**Nour and Zeina:** Can you confirm that you send mixed left/right values to P6 (2), and how `collection_ready` (11) and obstacles (13) will work?

**Everyone:** Do we stop on a leak (6)?

## When P5 changes again
1. `python tools/extract_p5.py <notebook>` copies Jaslim's classes without editing them.
2. Run the tests with `RIVA_P5_NOTEBOOK` and `RIVA_P4_PATH` set, then `python scenarios.py`.
3. Extra status fields are accepted. Changed or removed fields fail the tests and must be agreed, not patched around.
