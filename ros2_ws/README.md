# RIVA ROS 2 workspace (Team A sprint)

Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · Python 3.12

> **Status.** The algorithm cores and their 68 tests run and pass (plain Python). The ROS 2 build, the nodes, the
> launch files and Gazebo are **UNVERIFIED**: they were written against the Jazzy APIs but never executed. Follow
> `../docs/validation_plan.md` and record what you see.

## 1. Without ROS (any OS, 2 minutes)
```bash
cd AQUA-V3
pip install -r requirements-dev.txt
python3 -m pytest                       # expected: 68 passed
python3 experiments/run_scenarios.py    # results/lite_sim/SUMMARY.md + plots
```

## 2. Install on Ubuntu 24.04
```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz python3-colcon-common-extensions python3-rosdep \
                 ros-jazzy-teleop-twist-keyboard python3-numpy python3-matplotlib python3-yaml python3-pytest
sudo rosdep init || true; rosdep update
mkdir -p ~/riva_ws && cp -r AQUA-V3/ros2_ws/src ~/riva_ws/
cd ~/riva_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

## 3. Run (one command each)
```bash
ros2 launch riva_bringup sim_lite.launch.py demo:=waypoints   # light: no Gazebo, any laptop
ros2 launch riva_bringup gazebo.launch.py demo:=waypoints     # Gazebo pond world from riva_description
```
Other goals: `ros2 run riva_navigation send_goal coverage --area "0,-10 24,-10 24,4 0,4" --spacing 2.5`,
`send_goal home`, `send_goal cancel`.
Manual: `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/riva/manual/cmd_vel`.
E-stop: `ros2 topic pub --once /riva/safety/estop std_msgs/msg/Bool "{data: true}"`; reset:
`ros2 service call /riva/safety/reset std_srvs/srv/Trigger`.

## 4. Packages
See `../docs/architecture.md`. Interfaces: `../docs/interface_contract.md`. `riva_description` is the Rev G package,
unchanged.
