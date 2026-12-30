# Spawn RIVA into a running Gazebo Harmonic world. Args: oil, solar, exterior (true/false)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, PathJoinSubstitution, LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
def generate_launch_description():
    pkg = FindPackageShare("riva_description")
    args = [DeclareLaunchArgument(a, default_value="false") for a in ("oil", "solar", "exterior", "experimental_added_mass")]
    desc = ParameterValue(Command(["xacro ", PathJoinSubstitution([pkg, "urdf", "riva.urdf.xacro"]), " gazebo:=true",
                                   " oil:=", LC("oil"), " solar:=", LC("solar"), " exterior:=", LC("exterior"),
                                   " experimental_added_mass:=", LC("experimental_added_mass")]), value_type=str)
    return LaunchDescription(args + [
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "riva", "-z", "-0.116"]),
    ])
