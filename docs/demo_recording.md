# Recording the demo

## A. Without ROS (works on any laptop; this is what was actually run)
```bash
pip install -r requirements-dev.txt
python3 -m pytest                       # show "68 passed"
python3 experiments/run_scenarios.py    # regenerates results/lite_sim/ (≈ 1 min)
```
Show, in this order: `results/lite_sim/SUMMARY.md`, then `nav_waypoints_ideal/trajectory.png`,
`control_steps/control.png`, `nav_obstacle/trajectory.png`, `nav_geofence/trajectory.png`, `safety_timeouts/control.png`,
`loc_gnss_dropout/localization.png`. Say clearly: "lite simulator, estimated model".

## B. ROS 2 lite simulation (after `validation_plan.md` steps 0–8 pass)
1. Screen recorder (OBS or `gnome-screenshot`/`kazam`) at 1080p, 30 fps.
2. Terminal 1: `ros2 launch riva_bringup sim_lite.launch.py demo:=waypoints` (RViz opens; mission starts after 5 s).
3. Terminal 2: `ros2 topic echo /riva/navigation/status --field reason`.
4. At about 60 s, Terminal 3: `ros2 topic pub --once /riva/safety/estop std_msgs/msg/Bool "{data: true}"` → boat stops.
   Then `ros2 service call /riva/safety/reset std_srvs/srv/Trigger`.
5. `ros2 bag record -a` in parallel, so the plots in the report come from the same run.

## C. Gazebo (after steps 10–14 pass)
Same as B with `gazebo.launch.py`. Put Gazebo and RViz side by side.

Never edit a video to hide a failure. If something fails during the demo, keep it and explain the cause.
