"""Gazebo Harmonic bringup: riva_description pond world + RIVA model + the Team A stack.

    ros2 launch riva_bringup gazebo.launch.py
    ros2 launch riva_bringup gazebo.launch.py demo:=waypoints

Uses the RIVA pond and configurable vehicle model. Differences from
riva_description/launch/sim.launch.py, on purpose:
  * riva_teleop_mixer.py is NOT started: it publishes thrust directly and
    would bypass the safety arbiter (two motor controllers).
  * Gazebo odometry is bridged as /riva/sim/ground_truth/odom (evaluation only).
  * Thrust comes from riva_bridge/gz_actuator_bridge (ActuatorCommand -> N).

UNVERIFIED: Gazebo was not run in the design environment. Follow
docs/validation_plan.md step by step on Ubuntu 24.04 + Jazzy + Harmonic.
"""
import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("riva_description")
    bring = FindPackageShare("riva_bringup")
    lite = PathJoinSubstitution([bring, "config", "riva_lite.yaml"])
    gz = PathJoinSubstitution([bring, "config", "riva_gazebo.yaml"])
    bridge_cfg = PathJoinSubstitution([bring, "config", "ros_gz_bridge_riva.yaml"])

    def node(pkg, exe, **kw):
        # Gazebo overrides come last so they win over the lite values
        return Node(package=pkg, executable=exe, parameters=[lite, gz, {"use_sim_time": True}],
                    output="screen", **kw)

    world = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]),
        launch_arguments={"gz_args": ["-r ", PathJoinSubstitution([desc, "worlds", "pond.sdf"])]}.items())
    spawn = IncludeLaunchDescription(PathJoinSubstitution([desc, "launch", "spawn.launch.py"]),
                                     launch_arguments={"exterior": LaunchConfiguration("exterior"),
                                                       "experimental_added_mass": LaunchConfiguration("experimental_added_mass")}.items())
    demo = Node(package="riva_navigation", executable="send_goal", output="screen",
                arguments=["waypoints", "6,0 12,6 18,0 12,-5 6,6"],
                condition=LaunchConfigurationEquals("demo", "waypoints"))
    return LaunchDescription([
        DeclareLaunchArgument("exterior", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("demo", default_value="none"),
        DeclareLaunchArgument("experimental_added_mass", default_value="false",
                              description="Legacy coefficients can crash physics. For diagnosis only."),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", [
            PathJoinSubstitution([desc, ".."]), os.pathsep,
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")]),
        world,
        spawn,
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": bridge_cfg, "use_sim_time": True}]),
        Node(package="riva_description", executable="riva_collection_sim.py", output="screen",
             remappings=[("/riva/odom", "/riva/sim/ground_truth/odom")], parameters=[{"use_sim_time": True}]),
        node("riva_bridge", "gz_actuator_bridge"),
        node("riva_localization", "localization_node"),
        node("riva_localization", "evaluator_node"),
        node("riva_navigation", "navigation_node"),
        node("riva_control", "motion_controller_node"),
        node("riva_control", "safety_arbiter_node"),
        node("riva_control", "manual_input_node"),
        node("riva_control", "heartbeat_node"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([bring, "rviz", "riva_lite.rviz"])],
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))),
        TimerAction(period=15.0, actions=[demo]),
    ])
