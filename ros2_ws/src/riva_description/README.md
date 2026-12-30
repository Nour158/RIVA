# riva_description (Rev G) - ROS 2 Jazzy / Gazebo Harmonic / Ubuntu 24.04 / Python 3.12

## Build
```bash
mkdir -p ~/riva_ws/src && cp -r riva_description ~/riva_ws/src/
cd ~/riva_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install && source install/setup.bash
```
## Static checks
```bash
xacro src/riva_description/urdf/riva.urdf.xacro > /tmp/riva.urdf && check_urdf /tmp/riva.urdf
xacro src/riva_description/urdf/riva.urdf.xacro gazebo:=true exterior:=true solar:=true > /tmp/riva_B_solar.urdf && check_urdf /tmp/riva_B_solar.urdf
xacro src/riva_description/urdf/riva.urdf.xacro oil:=true > /tmp/riva_oil.urdf && check_urdf /tmp/riva_oil.urdf
```
## RViz (model + joint sliders)
```bash
ros2 launch riva_description display.launch.py
```
## Gazebo (pond with 18 floating debris items)
```bash
ros2 launch riva_description sim.launch.py                 # Config A
ros2 launch riva_description sim.launch.py exterior:=true  # Config B (closed, vented)
ros2 launch riva_description sim.launch.py exterior:=true solar:=true
ros2 launch riva_description sim.launch.py oil:=true       # Config C oil (trim ballast removed automatically)
```
## Teleop and example commands
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard                      # drives /cmd_vel -> mixer -> thrusters
ros2 topic pub --once /riva/wing_port/cmd_pos std_msgs/msg/Float64 "{data: 2.618}"   # open 30 deg (q = 180-30 deg)
ros2 topic pub --once /riva/wing_stbd/cmd_pos std_msgs/msg/Float64 "{data: 2.618}"
ros2 topic pub --once /riva/conveyor/cmd_vel std_msgs/msg/Float64 "{data: 3.33}"     # 0.1 m/s belt
ros2 topic pub -r 10 /riva/thruster_port/cmd_thrust std_msgs/msg/Float64 "{data: 5.0}"
ros2 topic echo /riva/bin/count ; ros2 topic echo /riva/bin/full
ros2 run riva_description riva_example_subscriber.py
ros2 topic hz /camera/image_raw ; ros2 topic hz /imu/data ; ros2 topic echo /gnss/fix --once
```
## Limitations (read before using results)
- Buoyancy: graded-buoyancy plugin acting on the hull collision boxes (sized for displacement); spawn z = -0.116 m.
- Hydrodynamics: ESTIMATED Fossen coefficients; thrust model from the SELLER CLAIM (1.6 kgf) until V01.
- Collection: riva_collection_sim.py is a counting model (intake box + speed gate), not a contact simulation.
- Gazebo, RViz, colcon and rosdep were NOT executed in the design environment (see ../validation_report.txt). Only the Python xacro expansion and URDF parsing checks were run.
