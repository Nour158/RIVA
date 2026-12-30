#!/bin/bash
set -e
HERE=$(dirname "$(realpath "$0")")
cd ~/RIVA_TeamA_Sprint/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=riva_check_$$ ROS_DOMAIN_ID=$((20+$$%80)) ROS_LOCALHOST_ONLY=1
export GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix --share riva_description)/..:${GZ_SIM_RESOURCE_PATH}"
grep -q experimental_added_mass "$(ros2 pkg prefix --share riva_description)/urdf/riva.urdf.xacro" || { echo "Patched workspace required"; exit 1; }
cd "$HERE"
set -o pipefail
python3 -u check.py "${1:-stop}" 2>&1 | tee latest.txt
