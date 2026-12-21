"""MoveIt + RViz + ros2_control for the robot arm, simulated or real.

    ros2 launch prog_robot robot.launch.py                              # simulation
    ros2 launch prog_robot robot.launch.py use_mock_hardware:=false     # real robot

Prefer simu.launch.py and real_robot.launch.py, which set use_mock_hardware.

With the real robot, ros2_control loads robot_hardware/RobotArmSystem, which
streams the trajectory controller's setpoints to the Arduino at 100 Hz. The
robot must be in its home pose (every joint at 0) when this starts.
It also shows a transparent "ghost" robot in RViz at the angles measured by
the encoders (use_ghost:=false to leave it out; J6 has no encoder).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_rsp_launch,
    generate_static_virtual_joint_tfs_launch,
)


def launch_setup(context):
    use_mock_hardware = LaunchConfiguration("use_mock_hardware").perform(context)
    real = use_mock_hardware.lower() == "false"

    moveit_config = (
        MoveItConfigsBuilder("Robot", package_name="robot_moveit_config")
        .robot_description(
            file_path="config/Robot.urdf.xacro",
            mappings={
                "use_mock_hardware": use_mock_hardware,
                "serial_port": LaunchConfiguration("serial_port").perform(context),
                "baud_rate": LaunchConfiguration("baud_rate").perform(context),
            },
        )
        .to_moveit_configs()
    )
    controllers_file = str(moveit_config.package_path / "config/ros2_controllers.yaml")

    entities = [
        generate_static_virtual_joint_tfs_launch(moveit_config),
        generate_rsp_launch(moveit_config),
        generate_move_group_launch(moveit_config),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[moveit_config.robot_description, controllers_file],
            output="screen",
        ),
    ]

    if LaunchConfiguration("use_scene").perform(context).lower() == "true":
        scene_file = PathJoinSubstitution([FindPackageShare("prog_robot"), "config", "scene.yaml"])
        entities.append(Node(package="prog_robot", executable="scene", parameters=[scene_file], output="screen"))

    ghost = real and LaunchConfiguration("use_ghost").perform(context).lower() == "true"
    if ghost:
        entities += [
            # The arm as measured by the encoders, in the TF frames ghost/...
            Node(package="prog_robot", executable="encoder_ghost", output="screen"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace="ghost",
                parameters=[moveit_config.robot_description, {"frame_prefix": "ghost/"}],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="ghost_base_tf",
                arguments=["--frame-id", "base_link", "--child-frame-id", "ghost/base_link"],
            ),
        ]

    if LaunchConfiguration("use_rviz").perform(context).lower() == "true":
        if ghost:  # moveit.rviz + the "Ghost (encoders)" display
            entities.append(SetLaunchConfiguration(
                "rviz_config",
                PathJoinSubstitution([FindPackageShare("prog_robot"), "config", "real_robot.rviz"])))
        entities.append(generate_moveit_rviz_launch(moveit_config))

    controllers = ["joint_state_broadcaster", "robot_arm_controller", "hand_controller"]
    if real:
        controllers.append("motors_controller")
    for controller in controllers:
        entities.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[controller, "--controller-manager", "/controller_manager"],
                output="screen",
            )
        )
    return entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_mock_hardware", default_value="true",
            description="true: simulated joints, false: the real robot over the serial port"),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/ttyACM0",
            description="Arduino Due programming port (real robot only)"),
        DeclareLaunchArgument(
            "baud_rate", default_value="250000",
            description="Must match LINK_BAUD in arduino_code/robot_firmware/config.h"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "use_scene", default_value="true",
            description="Add the collision objects of config/scene.yaml to the planning scene"),
        DeclareLaunchArgument(
            "use_ghost", default_value="true",
            description="Real robot: show the arm measured by the encoders as a transparent robot"),
        OpaqueFunction(function=launch_setup),
    ])
