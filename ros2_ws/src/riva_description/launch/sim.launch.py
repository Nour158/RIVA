# Full simulation: Gazebo world with debris + RIVA + bridge + teleop mixer + approximate collection + RViz
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
def generate_launch_description():
    pkg = FindPackageShare("riva_description")
    args = [DeclareLaunchArgument(a, default_value="false") for a in ("oil", "solar", "exterior")] + [DeclareLaunchArgument("rviz", default_value="true")]
    gz = IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]),
                                  launch_arguments={"gz_args": ["-r ", PathJoinSubstitution([pkg, "worlds", "pond.sdf"])]}.items())
    spawn = IncludeLaunchDescription(PathJoinSubstitution([pkg, "launch", "spawn.launch.py"]),
                                     launch_arguments={"oil": LC("oil"), "solar": LC("solar"), "exterior": LC("exterior")}.items())
    return LaunchDescription(args + [gz, spawn,
        Node(package="ros_gz_bridge", executable="parameter_bridge", parameters=[{"config_file": PathJoinSubstitution([pkg, "config", "ros_gz_bridge.yaml"]), "use_sim_time": True}]),
        Node(package="riva_description", executable="riva_teleop_mixer.py", parameters=[{"use_sim_time": True}]),
        Node(package="riva_description", executable="riva_collection_sim.py", parameters=[{"use_sim_time": True}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution([pkg, "rviz", "riva.rviz"])], condition=IfCondition(LC("rviz")),
             parameters=[{"use_sim_time": True}]),
    ])
