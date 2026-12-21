"""Simulation: MoveIt + RViz with simulated joints (mock hardware).

    ros2 launch prog_robot simu.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("prog_robot"), "launch", "robot.launch.py"])),
            launch_arguments={
                "use_mock_hardware": "true",
                "use_rviz": LaunchConfiguration("use_rviz"),
            }.items(),
        ),
    ])
