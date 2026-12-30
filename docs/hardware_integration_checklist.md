# Hardware integration checklist (do in this order; do not skip a gate)

Record every result in `results/hardware/<date>_<test>.md` with photos or logs. A failed item blocks the next gate.

## Gate 0: bench, propellers OFF
- [ ] ESP32 firmware subscribes **only** `/riva/actuators/command` (not `/riva/cmd_vel`). Update `hardware_interface.yaml`.
- [ ] MCU watchdog: stop publishing → ESC at 1500 µs within 0.5 s (measure with a scope or logic analyser).
- [ ] `ros2 topic info /riva/actuators/command` shows exactly **one** publisher (the arbiter).
- [ ] Physical E-stop cuts ESC power independently of software. Software E-stop latches; reset only when inputs are neutral.
- [ ] ESC arming and the 1100/1500/1900 µs end points match the ESC (calibrate the ESC first).
- [ ] Left/right and forward/reverse: command +0.2 on `left` only → port thruster turns forward.

## Gate 1: sensors on the bench
- [ ] Measure the GNSS antenna and IMU positions on the real hull; update `gnss_lever_arm_x/y` and the URDF if different.
- [ ] IMU axes: rotate the boat by hand; `ros2 topic echo /imu/data` yaw increases counter-clockwise (ENU). If NED, set
      `imu_yaw_is_ned:=true`.
- [ ] Magnetometer calibration with the thrusters powered (hard/soft iron). Check heading against a known landmark bearing;
      set `imu_yaw_offset_rad`.
- [ ] Static GNSS log for 10 min: compute CEP50 and drift; set `gnss_default_std_m` from data.
- [ ] Timestamps: sensor `header.stamp` close to system time (< 50 ms) and monotonic.

## Gate 2: in water, tethered (bollard)
- [ ] Bollard pull per thruster at 10 command levels, forward and reverse (spring scale or load cell). Replace the
      `ThrustMap` points. Record the dead band.
- [ ] Current at each level (power for return-home energy).

## Gate 3: open water, manual
- [ ] Manual drive through the arbiter (`/riva/manual/cmd_vel`). Release → neutral within 0.5 s.
- [ ] Straight runs at 3 command levels, GNSS speed over ≥ 30 s each, both directions (cancels current) → update
      `SpeedFeedforward` X_u, X_uu.
- [ ] Zig-zag (±20°) and pivot turns → yaw dynamics for re-tuning.

## Gate 4: open water, automatic (with a chase person and E-stop in hand)
- [ ] Heading hold: 4 steps of ±45° → overshoot, settling, steady error. Re-tune PID if needed; record new gains as
      "field gains" with date.
- [ ] Geofence drawn 10 m inside the real safe area for the first runs.
- [ ] 5-waypoint mission with 2 m tolerance; repeat 3 times; compute pass distances from the GNSS log.
- [ ] Heartbeat loss (unplug the GUI link) → neutral within 1 s.
- [ ] GNSS blocked (cover the antenna) → DEGRADED → LOST → LOCALIZATION_HOLD.
- [ ] Endurance run with power logging → replace `average_power_w`.
