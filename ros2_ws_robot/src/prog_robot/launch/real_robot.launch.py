"""Real robot: MoveIt + RViz, the trajectories are executed by the Arduino.

    ros2 launch prog_robot real_robot.launch.py [serial_port:=/dev/ttyACM0]

The robot must be in its home pose (every joint at 0) when this starts.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("baud_rate", default_value="250000"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("prog_robot"), "launch", "robot.launch.py"])),
            launch_arguments={
                "use_mock_hardware": "false",
                "serial_port": LaunchConfiguration("serial_port"),
                "baud_rate": LaunchConfiguration("baud_rate"),
                "use_rviz": LaunchConfiguration("use_rviz"),
            }.items(),
        ),
    ])
