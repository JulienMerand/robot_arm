# 6 DoF Robot Arm - ROS2 Humble

As a personnal project, I 3D printed and assembled a 6 DoF robot arm.
The base model is from [BCN3D](https://github.com/BCN3D/BCN3D-Moveo), to which I added the 6th joint.

<div style="display: flex;">
    <img src="/docs/images/Station.jpg" alt="Image 1" height="350">
    <img src="/docs/images/Robot.jpg" alt="Image 2" height="350">
</div>

The arm is driven by MoveIt 2 through **ros2_control**: the trajectory controller
streams position and velocity setpoints at 100 Hz to an Arduino Due, which drives
the stepper motors. RViz and the real robot follow the same setpoints, so the
robot moves smoothly and in step with the simulation.

Current step:
- ros2_control hardware interface and new firmware (this branch).

Next steps:
- TicTacToe game and mobile app, on top of the new controller
- Closed loop control with the magnetic encoders
- Embedded AI: Imitation Learning (VLAs), Reinforcement Learning

> The previous version, where the Arduino ran micro-ROS and received whole
> trajectories as topics (plus the TicTacToe game, the vision and the Flutter app),
> is kept on the [`micro_ros`](https://github.com/JulienMerand/robot_arm/tree/micro_ros) branch.

## Repository structure

```
robot_arm/
├── arduino_code/
│   ├── robot_firmware/        Arduino Due firmware: setpoint following, step generation, encoders
│   └── host_test/             runs the firmware's code on the PC against simulated hardware
├── ros2_ws_robot/           ROS 2 Humble colcon workspace
│   └── src/
│       ├── robot_description/   URDF / xacro, meshes
│       ├── robot_moveit_config/ MoveIt 2 configuration, ros2_control tags and controllers
│       ├── robot_hardware/      ros2_control hardware interface (serial link to the Arduino)
│       └── prog_robot/          launch files (simulation / real robot) and tools
├── docs/                    Images and TF tree exports
└── robot_arm.code-workspace VS Code multi-root workspace (open this file)
```

## How it works

```
MoveIt ──FollowJointTrajectory──► robot_arm_controller (JointTrajectoryController, 100 Hz)
                                        │ position + velocity of each joint, every 10 ms
                                        ▼
              simulation: mock_components/GenericSystem   (simu.launch.py)
              real robot: robot_hardware/RobotArmSystem   (real_robot.launch.py)
                                        │ serial, 250000 baud, binary frames
                                        ▼
                       Arduino Due: arduino_code/robot_firmware
```

**robot_hardware** (`RobotArmSystem`) is a ros2_control plugin. Every control cycle:
- `read()` takes the joint positions and velocities sent by the firmware (its step
  counts corrected by the encoders) and the raw encoder measures;
- `write()` sends the controller's position and velocity commands.

**robot_firmware** follows the latest setpoint:
- motor speed = setpoint velocity + `KP_POS` × position error, updated at 500 Hz,
  with speed and acceleration limits (`config.h`);
- the step pulses are made in a timer interrupt, so they never stop while the
  firmware talks to the PC or reads the encoders;
- the position is the step count corrected by the encoder (J1..J5);
- at the end of a move, a joint stops on the step nearest to its target
  (`SETTLE_STEPS`) instead of stepping back and forth around it;
- it sends the joint positions every 10 ms and the encoders every 40 ms;
- if the setpoints stop coming for 200 ms, it decelerates to a stop.

The encoders (AS5600, J1..J5) are reported as the `encoder_position` state
interface, on `/dynamic_joint_states`. They also close the control loop. The step
count alone does not see a motor lag under load, so at each read (every 40 ms) the
firmware moves its position a little towards the encoder (`ENCODER_GAIN`), and the
control loop compensates. The raw encoder angle does not drive the loop directly:
it is up to 40 ms old, which would make the joint oscillate.

Skipped steps are too large for this smooth correction. The firmware's
**missed-step supervisor** watches for them: when a joint's encoder and its step
count disagree by more than 5 deg of motor shaft (a skip is 7.2 deg, 4 full
steps) on two reads in a row, it sets the step count to the encoder, and the
control loop brings the joint back on the trajectory. ROS shows a warning such as
`[firmware] J4 missed steps: corrected -7.2 deg (1 times)`, at most once per
second per joint.

The serial protocol is described in
[`robot_hardware/protocol.hpp`](ros2_ws_robot/src/robot_hardware/include/robot_hardware/protocol.hpp)
and its copy [`robot_firmware/protocol.h`](arduino_code/robot_firmware/protocol.h): keep them in sync.

## Build

```bash
cd ros2_ws_robot
colcon build
source install/setup.bash
```

After switching from the `micro_ros` branch, delete the old build first
(`rm -rf build install log`): colcon does not remove the packages that no longer exist.

Flash the firmware: open `arduino_code/robot_firmware/robot_firmware.ino`, board
"Arduino Due (Programming Port)", libraries Servo and Wire. No other library is needed.

## Run

Simulation:
```bash
ros2 launch prog_robot simu.launch.py
```

Real robot (put it in its home pose first: every joint at 0):
```bash
ros2 launch prog_robot real_robot.launch.py serial_port:=/dev/ttyACM0
```

The launch asks you to confirm the home pose, then moves the arm to its `ready`
pose, once the controllers are active and the collision objects are in the planning
scene. If you answer no, nothing starts. `go_to_ready:=false` skips the question and
the move (in simulation, the move is off by default: `go_to_ready:=true` to have it).

Then plan and execute in RViz as usual. Opening the Due's programming port resets
the board, so the robot takes its zero at every launch, wherever the arm is: the
encoders are zeroed too, and nothing can detect a wrong start pose. **Bring the arm
back to its home pose before you stop the launch:**
```bash
ros2 run prog_robot go_to home
```
`go_to` takes any pose of the group `robot_arm` in `Robot.srdf`, and moves at 10 % of
the maximum speed (`--ros-args -p velocity_scaling:=0.2` to change it).

Both launches add the workspace's collision objects (ground, control box, camera
mast) to the planning scene. They are boxes listed in
`ros2_ws_robot/src/prog_robot/config/scene.yaml`: edit that file and rebuild to
change them, or pass `use_scene:=false` to plan without them.

Release the motors to move the arm by hand, then power them again (the firmware
takes the joint positions back from the encoders):
```bash
ros2 run prog_robot motors release
```
```bash
ros2 run prog_robot motors hold
```

If the zero is wrong (after a crash, or a bad encoder), release the motors, put every
joint back in its home pose by hand, J6 included, then:
```bash
ros2 run prog_robot motors zero
```
It asks for a confirmation, powers the motors and takes every joint to 0 there, as a
launch does. If an encoder worked and then stopped answering, it refuses: launch again.

While the motors are released, RViz shows the arm at the angles measured by the
encoders, so it follows your hand (J6 has no encoder: it stays where it was).

With the real robot, RViz also shows a transparent "ghost" robot at the encoder
angles, all the time: when the motors are powered, a gap between the robot and
its ghost means the arm does not keep up (missed steps, or a lag not corrected yet). An encoder that stops
answering keeps the last angle it gave, so a flaky cable does not make the arm
jump; J6, and a joint whose encoder never answered, follow the commands on the
ghost. `use_ghost:=false` leaves it out.

Check the hardware and the encoders:
```bash
ros2 control list_hardware_interfaces
```
```bash
ros2 topic echo /dynamic_joint_states
```

## Test without the robot

`fake_firmware.py` speaks the firmware's protocol on a pseudo-terminal and
follows the setpoints like the firmware does:
```bash
ros2 run robot_hardware fake_firmware.py --link /tmp/ttyROBOT
```
```bash
ros2 launch prog_robot real_robot.launch.py serial_port:=/tmp/ttyROBOT
```

`arduino_code/host_test` compiles the firmware's own code on the PC and runs it
against simulated motors (which can skip steps) and encoders, to check the
control loop and the missed-step supervisor:
```bash
arduino_code/host_test/run.sh
```

## Tuning

In [`arduino_code/robot_firmware/config.h`](arduino_code/robot_firmware/config.h):
- `MAX_STEP_RATE`, `MAX_STEP_ACCEL`: safety limits per motor. If a trajectory asks
  for more, the robot falls behind and `robot_hardware` warns
  "A motor reached its speed limit". Slow the trajectory down in MoveIt
  (velocity scaling) or raise the limit if the motor can do it.
  Keep the velocities of `robot_moveit_config/config/joint_limits.yaml` below these limits.
- `KP_POS`: how hard the motors correct a position error. Too high, a joint goes past
  its target when it catches up; too low, it catches up slowly.
- `SETTLE_STEPS`, `UNSETTLE_STEPS`: when a joint at rest stops, and how far from its
  target it must be to move again. If a joint still ticks at rest, raise `UNSETTLE_STEPS`.
- `ENCODER_GAIN`: how fast the encoder corrects the step count, per joint (0 = steps only).
- `STEPS_PER_DEG`: gear ratios, microstepping and directions.
- `MISSED_STEP_MOTOR_DEG`, `MISSED_STEP_READS`: when the missed-step supervisor
  corrects a joint (0 disables it for that joint). A joint that keeps being
  corrected while holding still (J4 under its payload) needs more holding torque:
  raise its driver current, or slow the moves down.
