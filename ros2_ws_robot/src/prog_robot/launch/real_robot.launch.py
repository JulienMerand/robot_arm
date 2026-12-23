"""Real robot: MoveIt + RViz, the trajectories are executed by the Arduino.

    ros2 launch prog_robot real_robot.launch.py [serial_port:=/dev/ttyACM0]

The robot must be in its home pose (every joint at 0) when this starts: that
pose becomes the zero, whatever it is, and nothing can detect a wrong one.
So the launch asks for a confirmation, then moves the arm to its ready pose.

    go_to_ready:=false      no question, the arm stays where it is

Before stopping, bring the arm back: ros2 run prog_robot go_to home
"""
import signal
import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def robot_launch(go_to_ready):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("prog_robot"), "launch", "robot.launch.py"])),
        launch_arguments={
            "use_mock_hardware": "false",
            "serial_port": LaunchConfiguration("serial_port"),
            "baud_rate": LaunchConfiguration("baud_rate"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "go_to_ready": go_to_ready,
        }.items(),
    )


def launch_setup(context):
    """Ask before the arm moves by itself. Nothing is started before the answer."""
    if LaunchConfiguration("go_to_ready").perform(context).lower() != "true":
        return [robot_launch("false")]
    if not sys.stdin.isatty():
        return [
            LogInfo(msg="No terminal to confirm the home pose: the arm will not go to its ready pose"),
            robot_launch("false"),
        ]
    # launch ignores Ctrl-C while this waits: give it back its usual effect
    previous = signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        answer = input("\nThe arm will move to its ready pose by itself.\n"
                       "Is it in its HOME pose (every joint at 0), with nothing in the way? [y/N] ")
    except (KeyboardInterrupt, EOFError):
        return [Shutdown(reason="cancelled")]
    finally:
        signal.signal(signal.SIGINT, previous)
    if answer.strip().lower() in ("y", "yes"):
        return [robot_launch("true")]
    # A wrong zero makes every later move wrong too: do not start at all
    return [Shutdown(reason="put the arm in its home pose, then launch again")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("baud_rate", default_value="250000"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "go_to_ready", default_value="true",
            description="Move the arm to its ready pose at the end of the startup (asks first)"),
        OpaqueFunction(function=launch_setup),
    ])
