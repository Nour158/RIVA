# P6 interfaces

Status: implemented in simulation; to be agreed with each owner. All times are integer milliseconds on one shared clock.

## P4 (Andrew) to P6: selected target
`VisionObservation` keeps all ten V0.2 fields: `valid`, `track_id`, `label`, `confidence`, `bbox_xywh`, `horizontal_error`, `aligned`, `frame_width`, `frame_height`, `frame_index`.

P6 adds `source_timestamp_ms`. **P4 V0.2 does not supply it.** P6 rejects a frame without it.

| P6 rejects a frame when | Reason logged |
|---|---|
| Capture time is missing, in the future, or older than 300 ms | `NO_TIMESTAMP`, `FUTURE_TIMESTAMP`, `STALE` |
| It is an exact repeat or an older frame | `OLD_OR_DUPLICATE_FRAME` |
| Frame number increases but capture time does not | `TIMESTAMP_NOT_INCREASING` |
| Frame number goes back while capture time increases | `CAMERA_RESTART` |
| Class is not in `allowed_labels` (`litter`, `bottle`, `mock_litter`, `mock_bottle`; any case) | `LABEL_NOT_ALLOWED` |
| Confidence is below 0.50 | `LOW_CONFIDENCE` |
| Box is more than 1 pixel outside the image | `BBOX_OUT_OF_FRAME` |
| Track ID is negative or not an integer, or another field is malformed | `BAD_...` |
| Image error disagrees with the box | `ERROR_BBOX_MISMATCH` |
| This track recently failed collection | `TARGET_IGNORED` |

**What a rejection does.** Every rejection except an exact repeat clears the current target and restarts the five-frame count. During APPROACH the motors are held at once. The last good target is remembered for 0.6 s only, to tolerate a brief loss; it never authorizes motion or COLLECT.

**Camera restart.** P6 discards the first frame, clears the target, persistence and ignored tracks, and cancels an approach, because old track IDs may now mean other objects.

**During COLLECT** the item leaves the camera view, so a blind creep is allowed for at most 4 s after the last sighting.

`p4_adapter.py` wraps `target.to_dict()` or reads Andrew's `detections.jsonl`. In that file `source_frame_time_ms` is video time, and is null for a live camera.

**To agree with Andrew:** capture timestamp and its clock. See `TEAM_DECISIONS.md`.

## P6 to Team A (Nour, Zeina): navigation
P6 sends `NavRequest`: `request_id`, `kind`, `timestamp_ms`, `reason`, `target_track_id`, `horizontal_error`.
`kind` is HOLD, SEARCH, APPROACH, COLLECT (creep forward) or RETURN.

Team A returns `NavStatus`: `timestamp_ms`, `active_request_id`, `localization_valid`, `propulsion_available`, `obstacle`, `collection_ready`, `home_reached`, `left_request`, `right_request`, pose and waypoint.

- Motor requests are already mixed by Team A. P6 forwards them to P5 unchanged, and only when `active_request_id` matches the current request.
- P6 performs no heading PID, localization or mixing.
- `horizontal_error` is an image value: negative left, positive right. It is not an angle, a distance or a motor command.

**To agree with Team A:**
- How `collection_ready` is measured. One camera box does not give distance.
- That motor requests go through P6's P5 link. The Rev G hardware file instead sends `/riva/cmd_vel` straight to the ESP32, which does the mixing itself.

## P6 to P5 (Jaslim): actuators
`P5Adapter` in `mock_mcu.py` is the only sender, so there is one session and one sequence stream.

| Request | Renewed | P5 limit |
|---|---|---|
| `heartbeat` | every 200 ms | 1,000 ms |
| `propulsion` | every 50 ms while moving | 400 ms |
| `conveyor` | every 200 ms while collecting | 700 ms |
| `wings` | once; retried only on `WING_BUSY` | P5 deadlines |
| `arm`, `disarm`, `reset`, `set_mode` | on demand | |

- Every reply must be a well-formed ACK for that exact command: matching session and sequence, and `accepted` true only with reason `OK`.
- Every status field is type- and range-checked. Extra fields are allowed. One bad field makes the whole message invalid.
- An unknown fault code is still a fault, shown as "unrecognised".
- A missing ACK, damaged reply or old telemetry never counts as success. Wings, conveyor and stops are confirmed only by telemetry newer than the command.
- If the arm reply is lost, P6 sends disarm until P5 confirms it.
- Wings are confirmed by both open switches and both locks; the conveyor by `RUNNING` with non-zero output.
- Telemetry older than 500 ms is communication loss. `connected` or `heartbeat_ok` false while armed is a fault.
- P6 never resets or rearms without an operator command.

**Updating P5:** `python tools/extract_p5.py <new notebook>`, then rerun the tests. `vendor/p5_fake_mcu.py` is Jaslim's code, unmodified.

**Version in use:** Jaslim's update of 25 December 2026, protocol v1 with extra telemetry. P6 requires the new fields.

| P5 reports | P6 does |
|---|---|
| `sensor_quality` for each of 16 readings | Checks that value and quality agree. An unusable reading must be null, never zero or false |
| An unusable critical reading (all except the bin sensor) | FAULT, naming the cause, for example `INVALID_BATTERY` or `STALE_CRITICAL_SENSOR` |
| Unusable `bin_full`. P5 blocks only the conveyor and stays armed | RETURN if permitted, otherwise SAFE_STOP |
| `conveyor_interlock` | Required when the bin is full or unknown |

**Still different from Rev G:** P5 trips at 11.0 V, while Rev G says stop at 11.8 V. P6 applies the Rev G values above P5's limit.

## Intake sensor to P6
`CollectionEvent`: unique `event_id`, `timestamp_ms`. It counts only while the conveyor is confirmed running during a collection, and once per ID. If P5 is not answering when the signal arrives, P6 waits for the next valid reply before deciding.

**This sensor does not exist in the P5 interface or the Rev G hardware interface.** It is simulated. The robot needs one, for example a beam sensor at the conveyor, before collected items can be counted.

## Open decisions
Motor mixing, battery thresholds, leak policy, clocks and collection feedback are listed with owners in `TEAM_DECISIONS.md`.
