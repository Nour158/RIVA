# Known limitations (read before quoting any result)

## Not verified at all
1. **ROS 2 / Gazebo never ran.** No `colcon build`, no launch, no Gazebo. Every node, launch file, message build and
   parameter file is UNVERIFIED. Expect first-run errors (parameter types, QoS, topic names); `validation_plan.md` lists the
   checks in order.
2. **No water test, no hardware.** Every number is from the lite simulator, whose model parameters are estimates.

## Model and sensor assumptions
3. Hydrodynamic coefficients (added mass, damping) come from `simulation_params.yaml`, which is partly stale (mass 32.9 vs
   35.1 kg); mass and inertia were taken from the URDF instead. The coefficients themselves were never identified.
4. Thrust curve: 15.7 N is a seller claim; reverse −11 N is assumed. Controller map and simulated "true" curve differ on
   purpose, so the sim shows the effect of a wrong map (≈ 10 % speed shortfall), but the real error is unknown.
5. Waves, wind, propeller wash and the collection wings' drag are not modelled. Only a uniform current.
6. GNSS errors are Gaussian + Gauss-Markov bias. Real multipath near banks and bridges can be worse and correlated.
7. IMU yaw is modelled as a magnetometer heading with slow bias wander. Hard/soft iron from the thrusters and the steel
   on the boat is not modelled; calibration on the hull is mandatory.

## Algorithm limits
8. **No closed-loop speed control** (no credible velocity estimate). Speed is open loop and depends on the thrust map.
9. **0.5 m waypoint tolerance needs RTK.** With CEP50 2.5 m GNSS, 2 m is the realistic tolerance.
10. Dead reckoning after GNSS loss lasts about 20 s before the filter reports LOST and the boat stops.
11. Obstacle data older than 1 s is treated as "no obstacles". If the perception node dies, the boat continues at full
    speed. A perception heartbeat (or "stale perception → slow mode") must be added before field tests with obstacles.
12. Obstacles are discs; banks and moored boats should come from the geofence, not from perception.
13. A* runs on a static grid built when the boat is blocked; moving obstacles are only handled by stop + wait.
14. The geofence keep-in margin (2 m) is entered under current (min 0.85 m from the fence in the sim). It is a buffer, not
    a hard wall; for a real river the fence must be drawn with this in mind.
15. Coverage assumes the collection swath ≥ spacing; strips are missed otherwise. Concave areas may be rejected.
16. Return-to-home energy uses an average power estimate (240 W) until the endurance test gives a real figure.

## Process
17. PID gains are simulation gains.
18. The heartbeat stand-in (`heartbeat_node`) makes AUTO possible without a ground station. It must be replaced by the
    real supervisor/GUI heartbeat before any field use.
19. Mission manager, telemetry and vision publishers are Team B work; only their message types exist.
