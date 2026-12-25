"""One-command lite simulation: simulator + localization + navigation + control + safety + RViz.

    ros2 launch riva_bringup sim_lite.launch.py                  # robot waits for a goal
    ros2 launch riva_bringup sim_lite.launch.py demo:=waypoints  # five-waypoint mission after 5 s
    ros2 launch riva_bringup sim_lite.launch.py demo:=coverage rviz:=false

No Gazebo needed (for virtual machines and laptops without a GPU).
UNVERIFIED: written for ROS 2 Jazzy; not executed in the design environment.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare("riva_bringup"), "config", "riva_lite.yaml"])
    rviz_cfg = PathJoinSubstitution([FindPackageShare("riva_bringup"), "rviz", "riva_lite.rviz"])

    def node(pkg, exe, **kw):
        return Node(package=pkg, executable=exe, parameters=[cfg], output="screen", **kw)

    demo_waypoints = Node(package="riva_navigation", executable="send_goal", output="screen",
                          arguments=["waypoints", "10,0 20,10 30,0 20,-8 10,10"],
                          condition=LaunchConfigurationEquals("demo", "waypoints"))
    demo_coverage = Node(package="riva_navigation", executable="send_goal", output="screen",
                         arguments=["coverage", "--spacing", "2.5", "--area", "0,-10 24,-10 24,4 0,4"],
                         condition=LaunchConfigurationEquals("demo", "coverage"))
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("demo", default_value="none", description="none | waypoints | coverage"),
        DeclareLaunchArgument("heartbeat", default_value="true",
                              description="run the stand-in supervisor heartbeat (AUTO needs it)"),
        node("riva_simulation", "sim_lite_node"),
        node("riva_localization", "localization_node"),
        node("riva_localization", "evaluator_node"),
        node("riva_navigation", "navigation_node"),
        node("riva_control", "motion_controller_node"),
        node("riva_control", "safety_arbiter_node"),
        node("riva_control", "manual_input_node"),
        node("riva_control", "heartbeat_node", condition=IfCondition(LaunchConfiguration("heartbeat"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg],
             condition=IfCondition(LaunchConfiguration("rviz"))),
        TimerAction(period=8.0, actions=[demo_waypoints, demo_coverage]),
    ])
