# Validation plan for the ROS 2 and Gazebo parts (UNVERIFIED until these steps pass)

Machine: Ubuntu 24.04, ROS 2 Jazzy desktop, Gazebo Harmonic (`ros-jazzy-ros-gz`). For each step write down the command,
the expected output and the actual output in `results/ros_validation.md`.

| # | Command | Expected | If it fails |
|---|---|---|---|
| 0 | `cd ~/riva_ws && source /opt/ros/jazzy/setup.bash && rosdep install --from-paths src -y --ignore-src` | all dependencies installed | install missing `ros-jazzy-*` packages by name |
| 1 | `colcon build --symlink-install` | 9 packages finished | `riva_interfaces` errors: check .msg field types; Python packages: check `setup.py` entry points |
| 2 | `colcon test --packages-select riva_localization riva_navigation riva_control && colcon test-result --verbose` | 59 tests, 0 failures | run `python3 -m pytest` at repo root to compare |
| 3 | `source install/setup.bash && ros2 interface show riva_interfaces/msg/ActuatorCommand` | message fields printed | step 1 did not build interfaces |
| 4 | `ros2 launch riva_bringup sim_lite.launch.py rviz:=false` | 9 nodes start, no exceptions | read the first traceback; most likely a parameter type (int vs float) |
| 5 | `ros2 topic hz /riva/localization/pose` / `/riva/navigation/guidance` / `/riva/actuators/command` | ≈ 20 / 10 / 50 Hz | node not running or timer failing |
| 6 | `ros2 topic info /riva/actuators/command -v` | publisher count **1** (`riva_safety_arbiter`) | something else publishes: find and remove it |
| 7 | `ros2 run riva_navigation send_goal waypoints "10,0 20,10 30,0 20,-8 10,10"` then `ros2 topic echo /riva/navigation/status --field state` | NAVIGATING → COMPLETED | check localization status is OK and the heartbeat runs |
| 8 | `ros2 topic pub --once /riva/safety/estop std_msgs/msg/Bool "{data: true}"` | `/riva/actuators/command` left/right = 0 immediately, `source` = 0 ESTOP | arbiter subscription missing |
| 9 | `ros2 bag record -a -o run1` during step 7 | bag for the report; can be replayed into `robot_localization` for comparison | — |
| 10 | `ros2 launch riva_bringup gazebo.launch.py` | Gazebo opens the pond with RIVA floating | check `GZ_SIM_RESOURCE_PATH` contains the `riva_description` share dir |
| 11 | `gz topic -l \| grep cmd_thrust` | `/model/riva/joint/propeller_port_joint/cmd_thrust` and stbd | if the namespace differs, fix both bridge YAML entries |
| 12 | `ros2 topic echo /imu/data --once` with the boat facing east in Gazebo | yaw ≈ 0 | if ≈ 90°, set `imu_yaw_offset_rad` (orientation reference); note it in the audit |
| 13 | `ros2 topic echo /riva/localization/eval` | position error ≈ GNSS noise level | lever arm sign or datum mismatch with `pond.sdf` |
| 14 | step 7 in Gazebo with `demo:=waypoints` | mission completes | compare with lite-sim behaviour; report differences, do not tune to hide them |
