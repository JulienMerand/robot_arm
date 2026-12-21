# 6 DoF Robot Arm - micro-ROS version (archive)

> **This branch is an archive.** It keeps the version of the project where the
> Arduino Due runs micro-ROS and receives whole MoveIt trajectories as topics.
> It is no longer developed: the `main` branch replaces it with a ros2_control
> hardware interface that streams setpoints to the Arduino at 100 Hz.
>
> Why it was replaced: the Arduino played each trajectory point with
> `runSpeedToPosition()`, which stops every motor at each point, then spent
> ~40 ms reading the encoders and publishing before the next one. A 2.9 s
> MoveIt trajectory took 5 s on the robot and moved in visible steps.

## 6 DoF Robot Arm - ROS2 Humble package

As a personnal project, I 3D printed and assembled a 6 DoF robot arm.
The base model is from [BCN3D](https://github.com/BCN3D/BCN3D-Moveo), to which I added the 6th joint.

<div style="display: flex;">
    <img src="/docs/images/Station.jpg" alt="Image 1" height="350">
    <img src="/docs/images/Robot.jpg" alt="Image 2" height="350">
</div>

Functionalities:
- Forward and Inverse Kinematics
- ROS2 (Humble) integration using MoveIt!
- Pick and Place using basic computer vision
- TicTacToe game: The robot plays autonomously against a human.
- Magnetic encoders (AS5600) on each stepper motor, read through an I2C multiplexer.

## Repository structure

```
robot_arm/
├── arduino_code/            Arduino Due firmware (one folder per sketch)
│   ├── main/                  full firmware: encoders + PID + micro-ROS
│   ├── pid_controller/        closed-loop PID tests
│   ├── test_encoders/         magnetic encoder tests
│   ├── i2c_diagnostic/        I2C bus / multiplexer diagnostic
│   ├── prog_micro_ros/        first micro-ROS communication tests
│   └── arduino_trajectory_following/
├── ros2_ws_robot/           ROS 2 Humble colcon workspace
│   └── src/
│       ├── robot_description/   URDF / xacro, meshes
│       ├── robot_moveit_config/ MoveIt 2 configuration (mock hardware)
│       ├── prog_robot/          Python nodes (kinematics, control, trajectory bridge)
│       ├── prog_robot_cpp/      C++ MoveIt nodes
│       └── tictactoe/           TicTacToe game + vision
├── flutter_app/             Mobile remote-control app (via rosbridge)
├── docs/                    Images and TF tree exports
└── robot_arm.code-workspace VS Code multi-root workspace (open this file)
```

## How this version works

1. MoveIt plans and executes on the mock hardware (RViz shows the motion).
2. `send_planned_traj` reads the plan on `/display_planned_path` and, when the
   execution starts, publishes the joint angles (degrees) on `/real_robot/traj`.
3. The Arduino (`arduino_code/main`) receives the trajectory through micro-ROS,
   plays it point by point, and publishes `/real_robot/status`,
   `/real_robot/measured/joints`, `/real_robot/encoder_states` and
   `/real_robot/debug/pid`.

## Usefull commands

Simulation:
```bash
ros2 launch prog_robot simu.launch.py
```

Sending MoveIt! trajectories to the robot:
```bash
ros2 run prog_robot send_planned_traj
```

micro-ROS agent on the serial port:
```bash
MicroXRCEAgent serial --dev /dev/ttyACM0 -b 115200
```

Enable / release the motors:
```bash
ros2 topic pub --once /real_robot/enable_motors std_msgs/msg/Bool "{data: true}"
```

Reset the encoder measures to 0.0:
```bash
ros2 topic pub --once /real_robot/reset std_msgs/msg/Empty "{}"
```

rosbridge server (for the Flutter app):
```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

Flutter on the phone (connect over USB first if it fails, then unplug):
```bash
adb tcpip 5555
adb connect 192.168.1.44
```
