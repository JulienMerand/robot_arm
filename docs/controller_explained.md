# How the robot arm controller works

This guide follows one command, from `ros2 launch prog_robot real_robot.launch.py`
to the step pulses on the motors. It then explains every C++ function of
`robot_hardware`, and what you need to know to rebuild it yourself.

It describes the code at commit `511d912` plus the encoder feedback of section 5 and the joint limits of section 8, with ROS 2 Humble, `controller_manager`
2.44 and `ros2_controllers` 2.38. The log lines and measurements come from running
the launch file against `fake_firmware.py`, not from the real arm.

1. [The idea in one page](#1-the-idea-in-one-page)
2. [What happens when you launch](#2-what-happens-when-you-launch)
3. [One control cycle, every 10 ms](#3-one-control-cycle-every-10-ms)
4. [The C++ code, function by function](#4-the-c-code-function-by-function)
5. [The Arduino side](#5-the-arduino-side)
6. [Releasing, holding and zeroing the motors](#6-releasing-holding-and-zeroing-the-motors)
7. [When something fails](#7-when-something-fails)
8. [Traps to know about](#8-traps-to-know-about)
9. [Rebuilding it yourself](#9-rebuilding-it-yourself)
10. [Debugging commands](#10-debugging-commands)

---

## 1. The idea in one page

```
RViz / MoveIt                plans a path, gives it timing
   │  FollowJointTrajectory action: a list of (time, position, velocity) points
   ▼
robot_arm_controller         JointTrajectoryController, from ros2_controllers
   │  every 10 ms: "at this instant, be at position p with velocity v"
   ▼
RobotArmSystem               robot_hardware: YOUR code, a ros2_control plugin
   │  serial, 250000 baud, binary frames
   ▼
robot_firmware               Arduino Due: YOUR code
   │  every 2 ms: motor speed = v + KP * (p - current position)
   ▼
step pulses                  timer interrupt at 25 kHz
```

Each layer runs faster than the one above and knows less. MoveIt knows about
obstacles, the trajectory controller only about time, the firmware only about the
latest setpoint, and the interrupt only about a speed.

Four words to keep apart:

| Word | Meaning here |
|---|---|
| **Controller** | A plugin that computes commands from states. You only *configure* these (`ros2_controllers.yaml`); they come from ROS packages. |
| **Hardware component** | A plugin that talks to the real device. This is `RobotArmSystem`, the part you wrote. |
| **Interface** | One named number shared by the two, such as `Joint1/position`. *Command* interfaces go to the robot, *state* interfaces come from it. |
| **Controller manager** | The program that loads both and runs the loop: `ros2_control_node`. |

A controller never knows what hardware is behind an interface. That is why
`simu.launch.py` can swap `RobotArmSystem` for `mock_components/GenericSystem` and
leave the rest alone.

---

## 2. What happens when you launch

### 2.1 The launch files

[`real_robot.launch.py`](../ros2_ws_robot/src/prog_robot/launch/real_robot.launch.py)
is a thin wrapper. It declares `serial_port`, `baud_rate` and `use_rviz`, then includes
[`robot.launch.py`](../ros2_ws_robot/src/prog_robot/launch/robot.launch.py) with
`use_mock_hardware:=false`.

`use_scene` and `use_ghost` are declared only in `robot.launch.py`, but you can still
pass them to `real_robot.launch.py`: launch arguments are visible to included files.

`robot.launch.py` does its work inside an `OpaqueFunction`. Normally a launch argument
is a *substitution*, whose value is unknown while Python runs. `OpaqueFunction` runs
later, when `.perform(context)` can return the real string. That is needed here for
`if real:` and to pass the values to xacro.

### 2.2 The URDF selects the hardware

`MoveItConfigsBuilder` runs xacro on `Robot.urdf.xacro` with the launch arguments.
[`Robot.ros2_control.xacro`](../ros2_ws_robot/src/robot_moveit_config/config/Robot.ros2_control.xacro)
then generates this for the real robot:

```xml
<ros2_control name="RobotArmSystem" type="system">
  <hardware>
    <plugin>robot_hardware/RobotArmSystem</plugin>
    <param name="port">/dev/ttyACM0</param>
    <param name="baud_rate">250000</param>
    <param name="zero_on_start">true</param>
  </hardware>
  <joint name="Joint1">
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="encoder_position"/>  <!-- J1..J5 only -->
  </joint>
  <!-- ... Joint2 to Joint6, then "Servo Joint" (the gripper) ... -->
  <gpio name="motors">
    <command_interface name="enable"/>
    <state_interface name="enable"/>
  </gpio>
</ros2_control>
```

This block is the contract between ROS and your C++. It arrives in `on_init()` as a
`HardwareInfo` structure. The joint **order** matters, because the code uses the index
as the firmware's joint number.

### 2.3 The processes started

| Process | Role |
|---|---|
| `ros2_control_node` | The controller manager. Loads `RobotArmSystem` and runs the 100 Hz loop |
| 4 × `spawner` | Each asks the controller manager to load, configure and activate one controller, then exits |
| `move_group` | MoveIt: planning and execution |
| `robot_state_publisher` | `/joint_states` + URDF → TF frames |
| `static_transform_publisher` | The fixed `world` → `base_link` transform |
| `scene` | Adds the collision boxes of `scene.yaml` to MoveIt, then exits |
| `encoder_ghost`, a second `robot_state_publisher` and static transform | The transparent robot at the encoder angles |
| `rviz2` | Display (`use_rviz:=false` to skip it) |

The four controllers, from
[`ros2_controllers.yaml`](../ros2_ws_robot/src/robot_moveit_config/config/ros2_controllers.yaml):

| Controller | Writes | Purpose |
|---|---|---|
| `joint_state_broadcaster` | nothing | Publishes the states on `/joint_states` and `/dynamic_joint_states` |
| `robot_arm_controller` | position + velocity of J1..J6 | Follows trajectories |
| `hand_controller` | `Servo Joint/position` | Gripper |
| `motors_controller` | `motors/enable`, `motors/zero` | Powers / releases the motors, sets the zero (real robot only) |

### 2.4 The startup, in order

Everything starts at once, but this chain inside `ros2_control_node` is sequential:

```
Loading hardware 'RobotArmSystem'          pluginlib finds the class in the .so
Initialize hardware                        on_init()
                                           export_state_interfaces()
                                           export_command_interfaces()
'configure' hardware                       on_configure()
   Opened /dev/ttyACM0 at 250000 baud, waiting for the robot firmware...
   Robot firmware connected, motors powered
'activate' hardware                        on_activate()
update rate is 100 Hz                      the read / update / write loop starts
Loading controller '...'                   the spawners get their answers
You can start planning now!                move_group is ready, seconds later
```

Inside `on_configure()`, on the real robot:

1. Opening the Due's programming port **resets the board**.
2. The firmware boots, powers the motors, and sets its step counts to 0.
3. The PC waits up to 5 s for a first `MSG_STATE`.
4. The PC sends `MSG_SET_POSITION` with six zeros: "you are at zero now".
5. It waits for two more states, then copies the position into the commands, so that
   the first command means "stay where you are".

**This is why the arm must be in its home pose at launch.** A stepper does not know its
angle, and the encoders sit on the motor shafts, so behind a gearbox they cannot tell
which turn they are on. The firmware therefore *assumes* zero. If the arm is elsewhere, every later position is wrong by that offset, and so is MoveIt's
collision checking.

Before the hardware is active, the spawners simply wait. If it fails to configure, the
whole `ros2_control_node` aborts (see [section 7](#7-when-something-fails)).

---

## 3. One control cycle, every 10 ms

`ros2_control_node` runs three steps in a loop, one after the other in the same thread:

```
read()     RobotArmSystem: empty the serial port, update the state variables
update()   each active controller: read the states, compute, write the commands
write()    RobotArmSystem: send the command variables to the Arduino
```

Because they run in sequence, plain `double` variables can be shared without a lock.

**An example.** You press *Execute* in RViz:

1. MoveIt sends the timed trajectory to
   `/robot_arm_controller/follow_joint_trajectory`.
2. In each `update()`, the controller finds the two points around "now" and
   interpolates between them with a spline. It writes, say, `Joint1/position = 0.253`
   and `Joint1/velocity = 0.5`.
3. `write()` packs the 6 positions, 6 velocities and the gripper into one 57-byte
   frame.
4. The firmware stores it. Every 2 ms it adjusts the motor speeds to follow it.
5. Every 10 ms the firmware reports its position, and the next `read()` picks it up.

Measured with the fake firmware on this PC: setpoints left every 10.0 ms on average
(99 % within 11.5 ms, worst 20.1 ms), and J1 followed a 0.5 rad/s move within
0.0014 rad (measured when `KP_POS` was 20).

### Why send the velocity too?

With position only, the firmware's law would be `speed = KP * error`. To move at speed
`v` it then needs a permanent error of `v / KP`: at 0.5 rad/s with `KP = 10`, a lag of
0.05 rad (2.9°).

Sending `v` as **feed-forward** removes that lag. The motor already runs at the right
speed, and `KP` only corrects what is left. The motors also never stop between two
setpoints, which is what makes the motion smooth.

### Where is the PID?

There is none in ROS. With position + velocity command interfaces, the trajectory
controller passes the interpolated values straight through. The only feedback loop is
the `KP_POS` line in the firmware. Its feedback is the **step count corrected by the
encoder** ([section 5](#5-the-arduino-side)).

---

## 4. The C++ code, function by function

```
robot_hardware/
├── robot_hardware.xml                    declares the plugin to pluginlib
├── include/robot_hardware/
│   ├── robot_arm_system.hpp              the plugin class
│   ├── serial_port.hpp                   a small serial port class
│   └── protocol.hpp                      frame format, shared with the firmware
├── src/
│   ├── robot_arm_system.cpp              the plugin (4.1 to 4.3)
│   ├── serial_port.cpp                   open / read / write (4.4)
│   └── custom_baud.cpp                   non-standard baud rates (4.5)
├── scripts/fake_firmware.py              simulated Arduino
└── test/test_protocol.cpp                unit tests of the protocol
```

### 4.1 `robot_arm_system.cpp`: the lifecycle

`RobotArmSystem` inherits from `hardware_interface::SystemInterface`, the ros2_control
base class for a device with several joints. You override its functions, and the
controller manager calls them.

```
            on_init            on_configure          on_activate
 (created) ────────► UNCONFIGURED ────────► INACTIVE ────────► ACTIVE
                          ▲                 │   ▲                │
                          └── on_cleanup ───┘   └─ on_deactivate ┘
```

#### `has_interface(list, name)` and `seconds_since(t)`
Two helpers in an anonymous namespace, so they are private to this file. The first
searches an interface list by name. The second measures elapsed time with
`steady_clock`, which never jumps, unlike the system clock.

#### `on_init(info)`
Checks the URDF. **It does not touch the hardware.**

- Calls the base class first, which copies `info` into `info_`.
- Sets the encoder states to NaN: "no measurement yet".
- Reads the parameters. They are always strings, hence `std::stoi` / `std::stod`, in a
  `try` because these throw on bad text.
- Requires 6 arm joints, plus an optional 7th for the gripper.
- Checks that each joint has the expected interfaces, and that J6 does not declare an
  encoder.
- Starts the gripper state at the URDF's `initial_value` and its command at NaN,
  meaning "nobody has commanded it".
- Accepts only a GPIO called `motors`, with command and state `enable`.

Failing here with a clear message is far better than a robot that moves the wrong joint.

#### `export_state_interfaces()` and `export_command_interfaces()`
These give ros2_control a **name** and a **pointer** for each number:

```cpp
interfaces.emplace_back(name, HW_IF_POSITION, &pos_state_[i]);
```

From then on, when a controller writes `Joint1/position`, it writes directly into
`pos_cmd_[0]`. There is no message and no copy.

The consequence: those variables must never move in memory. That is why they are
`std::array` members. A `std::vector` that grew after the export would leave the
controllers with dangling pointers.

#### `on_configure()`
Opens the link and synchronises both sides, as described in
[section 2.4](#24-the-startup-in-order). At the end it sets `motors_cmd_` and
`sent_motors_` to the state the firmware reports, so that nothing is switched by
accident, and sets each position command to the current position.

#### `on_activate()`
Sets the commands to the current position again, with zero velocity, and restarts the
timeout clock. Without this, a command left from before could make the arm jump.

#### `on_deactivate()`
Sends one last setpoint, "hold where you are". The motors stay powered on purpose,
otherwise the arm would fall.

#### `on_cleanup()`
Closes the port.

### 4.2 `robot_arm_system.cpp`: the loop

#### `read()`
1. `poll_serial()` handles everything that has arrived. A port error returns `ERROR`.
2. If the last `MSG_STATE` is older than `state_timeout_` (0.5 s), returns `ERROR`.

It never waits for data. If nothing new arrived, the previous state stays in place.

#### `write()`
1. **Motors.** If the `motors/enable` command changed, sends one `MSG_ENABLE`. It is
   sent only on a change, by comparing with `sent_motors_`. When powering on, it sets
   `syncing_`.
2. **Gripper.** The servo has no feedback, so its state is a copy of its command.
3. **Zero.** `update_zero()` handles a `motors/zero` request (section 6).
4. **Setpoint.** While `syncing_` or during a zero, sends nothing. Otherwise sends the setpoint, in
   "hold" mode if the motors are released.

#### `send_setpoint(hold)`
Builds the 13 floats: 6 positions, 6 velocities, gripper. With `hold`, or if a command
is NaN, it uses the current position and zero velocity. A NaN gripper means "no
command", so the firmware leaves the servo alone.

#### `send(type, payload, len)`
Wraps the payload in a frame with `protocol::encode` and writes it.

#### `poll_serial()`
Reads blocks until the port is empty and feeds each byte to the parser. Each time the
parser reports a complete frame, it calls `handle_frame()`. If several states are
waiting, all are handled and the newest wins.

#### `wait_for_states(count, timeout_s)`
Waits until `count` **new** states arrive, polling every 5 ms. It blocks, so it is used
only in `on_configure()`, never in the loop. After the position reset it waits for
**two** states, because the first may have been sent before the firmware handled the
reset.

#### `handle_frame()`
Sorts the frame by type. Each case checks the length first, then uses `memcpy` to
extract the floats. A pointer cast would be undefined behaviour (alignment and aliasing).

- **`MSG_STATE`**: updates positions, velocities and flags, and notes the time. If
  `syncing_` and the motors are now powered, copies the new position into the commands
  and ends the sync. If the firmware reports a saturated motor, warns at most once
  every 2 s.
- **`MSG_ENCODERS`**: updates each encoder that answered. The others keep their last
  good value, so that a loose cable does not make the ghost jump.
- **`MSG_LOG`**: prints the firmware's text in the ROS log, prefixed with `[firmware]`.

#### `PLUGINLIB_EXPORT_CLASS(...)`
The last line. It registers the class so that pluginlib can create it from the name in
the URDF. Three things must agree: this macro, `robot_hardware.xml`, and
`<plugin>robot_hardware/RobotArmSystem</plugin>`.

### 4.3 The member variables that matter most

| Variable | Role |
|---|---|
| `pos_state_`, `vel_state_` | What the firmware reports. Read by the controllers |
| `pos_cmd_`, `vel_cmd_` | What the controllers want. Written by them through pointers |
| `encoder_state_` | Last good encoder angles, NaN until the first |
| `motors_cmd_` / `motors_state_` / `sent_motors_` | Wanted / reported / last sent. Three because the answer comes later than the order |
| `syncing_` | Motors just powered, position not known yet: send no setpoint |
| `state_count_`, `last_state_time_` | Used to detect new data and lost links |

### 4.4 `serial_port.cpp`

A thin class over the Linux serial API. It has no ROS dependency.

#### `to_speed(baud_rate)`
Linux describes standard speeds with constants (`B115200`...), not numbers. Returns 0
if the speed is not standard, and 250000 is not.

#### `open(port, baud_rate)`
- `O_NONBLOCK`: reads return at once, even with no data. Essential in a control loop.
- `O_NOCTTY`: the port must not become the program's terminal.
- `cfmakeraw`: turns off everything Linux does for text terminals. Without it, a `0x0D`
  byte inside a float would become `0x0A`, and `0x03` would be swallowed as Ctrl+C.
- `CLOCAL | CREAD`: ignore modem signals, enable reception.
- Clears `CSTOPB` and `CRTSCTS`: one stop bit, no hardware flow control.
- For a custom rate, sets a placeholder speed, then calls `set_custom_baud`.
- `tcflush` discards old bytes.

#### `close()` and `~SerialPort()`
Close the port, and make sure it is closed when the object is destroyed (RAII).

#### `read_some(buffer, size)`
Returns the number of bytes read, 0 if nothing is available, −1 on a real error.
`EAGAIN` is not an error: it is how a non-blocking read says "nothing yet".

#### `write_all(data, size, timeout_ms = 20)`
`write()` may accept only part of the data, so this loops until all is sent. If the
output buffer is full, `poll()` waits for room, up to 20 ms.

### 4.5 `custom_baud.cpp`

`set_custom_baud(fd, baud_rate)` uses the Linux-only `termios2` structure and the
`BOTHER` flag to set any speed. It is in its own file because `<asm/termbits.h>` and
`<termios.h>` define the same names and cannot be included together.

**Why 250000?** Both chips divide a clock to make the baud rate, and 250000 is exact on
both. At 230400, one is 3.6 % too fast and the other 3.5 % too slow, so bytes arrive
corrupted. The calculation is in
[`config.h`](../arduino_code/robot_firmware/config.h).

### 4.6 `protocol.hpp`

```
0xAA 0x55 | type | len | payload (0 to 64 bytes) | crc8(type, len, payload)
```

For example, "power the motors" is `AA 55 02 01 01 C4`.

| Message | Direction | Content | Frame size | Rate |
|---|---|---|---|---|
| `SETPOINT` 0x01 | PC → robot | 6 positions, 6 velocities, gripper | 57 bytes | 100 Hz |
| `ENABLE` 0x02 | PC → robot | 1 = powered, 0 = released | 6 bytes | on change |
| `SET_POSITION` 0x03 | PC → robot | 6 positions | 29 bytes | at startup |
| `STATE` 0x81 | robot → PC | 6 positions, 6 velocities, flags | 54 bytes | 100 Hz |
| `ENCODERS` 0x82 | robot → PC | 5 angles, 5 error codes | 30 bytes | 25 Hz |
| `LOG` 0x83 | robot → PC | level, text | variable | on event |

At 250000 baud the link carries 25000 bytes/s each way, so this uses about 25 % of it.

- **`crc8`, `frame_crc`**: the checksum that detects corrupted bytes.
- **`encode`**: builds a complete frame.
- **`Parser::feed(byte)`**: a state machine that takes one byte at a time and returns
  `true` when a valid frame is complete. Byte by byte, because a serial port is a
  *stream*: one read may return half a frame, or three. After garbage, it finds the
  next `AA 55` by itself.

Floats are sent as raw memory. That works because the PC and the Due are both
little-endian with IEEE 754 floats. The file has a twin,
[`protocol.h`](../arduino_code/robot_firmware/protocol.h): **change both together**.

---

## 5. The Arduino side

The plugin is only half of the controller. The other half is
[`arduino_code/robot_firmware`](../arduino_code/robot_firmware/).

| Task | Period | Where |
|---|---|---|
| Step pulses | 40 µs | `TC6_Handler()`, timer interrupt |
| Motor speeds | 2 ms | `controlUpdate()` |
| Send `STATE` | 10 ms | `sendState()` |
| Read one encoder | 8 ms (all five in 40 ms) | `encoderUpdate()` |
| Receive frames | whenever bytes arrive | `loop()` → `handleFrame()` |

**The control law**, for each motor in `controlUpdate()`:

```
target = setpoint position + setpoint velocity * age of the setpoint   (50 ms at most)
position = step count + encoder correction
speed    = setpoint velocity + KP_POS * (target - position)
```

`speed` is then limited in value and in acceleration. The "age" term exists because
setpoints arrive every 10 ms but the law runs every 2 ms: it estimates where the
trajectory is now.

**Settling.** A target is almost never exactly on a step, so the error is never
exactly 0. With the law alone, a joint at rest steps forward, goes slightly past the
target, steps back, and so on: 0.225° of motion on J4 and J6. Lowering `KP_POS` only
makes this slower. So when the setpoint velocity is 0, a motor stops once it is within
`SETTLE_STEPS` (0.5) of its target, and moves again only beyond `UNSETTLE_STEPS` (1).

**Pulses in an interrupt.** Reading an encoder takes about 3 ms. If `loop()` made the
pulses, they would pause each time. Instead `loop()` only sets a speed, and the
interrupt adds a number to a 32-bit counter at each tick: when it overflows, a step is
due.

**The encoders** are on the motor shafts, before the gearbox. Each one is read every
40 ms, too late to drive a 2 ms loop directly. The step count gives the fast part of
the position, and the encoder its slow correction. At each read, in `useEncoder()`:

```
correction += ENCODER_GAIN * (encoder - step count - correction)
```

The motor steps change the encoder and the step count together, so they cancel out in
this difference. The correction does not depend on what the control loop does, which
is why it cannot make the loop oscillate. While the joint moves, the part of the
difference that the timing of the read explains is ignored.

A skip is too large for this. When an encoder and the step count differ by more than 5° of
motor shaft on two reads in a row, the firmware corrects the step count, and the
control law brings the joint back.

**The watchdog.** If no setpoint arrives for 200 ms, the motors decelerate to a stop
and stay powered.

| Joint | Steps per degree | One step | Speed limit |
|---|---|---|---|
| J1 | 45.56 | 0.022° | 88°/s (1.53 rad/s) |
| J2 (two motors) | 24.22 | 0.041° | 165°/s (2.88 rad/s) |
| J3 (full steps) | 12.22 | 0.082° | 123°/s (2.14 rad/s) |
| J4, J6 | 4.44 | 0.225° | 900°/s (15.71 rad/s) |
| J5 | 19.56 | 0.051° | 205°/s (3.57 rad/s) |

---

## 6. Releasing, holding and zeroing the motors

`ros2 run prog_robot motors release` / `hold` / `zero` is the most delicate sequence, because
the arm moves while nobody controls it.

**Release**
1. Deactivate `robot_arm_controller`, so that nothing commands the arm.
2. Publish `[0, 0]` (enable, zero) on `/motors_controller/commands`. `write()` sends `MSG_ENABLE 0`.
3. The firmware cuts the current and now reports the **encoder** angles for J1..J5, so
   RViz follows your hand. J6 has no encoder and keeps its old value.

**Hold**
1. Publish `[1, 0]`. `write()` sends `MSG_ENABLE 1`, sets `syncing_`, and stops sending
   setpoints.
2. The firmware sets its step counts from the encoders, then powers the motors.
3. The next `MSG_STATE` with the "enabled" flag carries the true position.
   `handle_frame()` copies it into `pos_cmd_` and clears `syncing_`.
4. Reactivate `robot_arm_controller`.

Step 3 is the important one. The old `pos_cmd_` still holds the position from *before*
the release, and sending it would make the arm rush back. By default the trajectory
controller also starts from the last value of the command interface
(`set_last_command_interface_value_as_state_on_activation` is true), so correcting
`pos_cmd_` corrects the controller too.

In the test, J1 was released at 1.003 rad and moved to 1.945 rad. The first setpoint
after `hold` was 1.945 rad: no jump.

**Zero** (the arm was put back in its home pose by hand)
1. Deactivate `robot_arm_controller`. The hardware refuses the zero while a controller
   commands the arm: that controller would bring the arm back to its old position.
2. Publish `[1, 1]`. `write()` powers the motors if needed, and sends no setpoint until
   the zero is over, so the arm is never sent to a position measured from the old zero.
3. Wait for a good read of every encoder that has worked before. If an encoder dropped
   out while the arm was moved, its rotation would otherwise be counted after the zero,
   and the firmware would move the joint to "correct" it. After 2 s, the zero is refused.
4. Send `MSG_SET_POSITION` with zeros, as at startup. When `MSG_STATE` reports 0
   everywhere, `pos_cmd_` is set to 0 and the state `motors/zero` goes to 1.
5. Publish `[1, 0]`, ready for the next request, and reactivate `robot_arm_controller`.

---

## 7. When something fails

| Failure | What happens | What to do |
|---|---|---|
| Port missing, or no permission | `cannot open ...`, then `ros2_control_node` **aborts** with a stack trace. The other nodes keep running and the spawners wait | Check the cable and port. Your user must be in the `dialout` group |
| Wrong baud rate, or firmware not flashed | `No state from the robot firmware ... within 5.0 s`, then the same abort | Flash it, or compare `baud_rate` with `LINK_BAUD` |
| Link lost while running | See below | Home the arm and relaunch |
| PC side stops (crash, Ctrl+C) | The firmware's watchdog stops the arm after 200 ms, motors powered | Home the arm and relaunch |
| Motor too slow for the trajectory | `A motor reached its speed limit`. The arm falls behind, then catches up | Slow the trajectory down |
| Motor skips steps | `[firmware] J4 missed steps: corrected ...` | If it repeats: more motor current, or slower moves |
| Encoder stops answering | `[firmware] Encoder J5 not responding`. Motion continues on the step count, with the last correction kept | Check the cable |

### Losing the link is permanent

I tested this by freezing the fake firmware for a few seconds. After 0.5 s:

- `RobotArmSystem` logs `No state from the robot firmware for 0.51 s`, **once**;
- the hardware component becomes `unconfigured`, and `read()` and `write()` are no
  longer called;
- it does **not** recover when the firmware talks again;
- `ros2 control list_controllers` still shows every controller as **`active`**, which
  is misleading. `ros2 control list_hardware_components` tells the truth.

Do not reactivate it with `ros2 control set_hardware_component_state`. That runs
`on_configure()` again, which resets the Due and declares the *current* pose to be
zero. Home the arm and relaunch.

---

## 8. Traps to know about

**The gripper moves at startup.** When `hand_controller` activates, it commands the
initial value from `initial_positions.yaml` (−0.6458 rad), so the servo goes to 143°.
Keep your fingers away.

**"Goal reached" does not prove the arm arrived.** The trajectory controller sees the
step count corrected by the encoder: the motor shaft, not the joint after the gearbox
(and J6 has no encoder). Also, no position tolerances are set in
`ros2_controllers.yaml`, and the default of 0 means "not checked". To make it abort
when the arm falls behind, add for example:

```yaml
robot_arm_controller:
  ros__parameters:
    constraints:
      Joint1: {trajectory: 0.1, goal: 0.02}
```

**MoveIt's speed sliders need real joint limits.** The sliders are a fraction of the
limits in
[`joint_limits.yaml`](../ros2_ws_robot/src/robot_moveit_config/config/joint_limits.yaml).
That file used to allow 100 rad/s, with no acceleration limit. MoveIt then fell back to
1 rad/s² and **ignored both sliders**. The limits are now just below the firmware's for
J1, J2, J3 and J5, and 3.0 rad/s for J4 and J6. The acceleration limit is 1 rad/s²
everywhere. Planned duration of a J1 move from −1 to +1 rad:

| Velocity slider | Acceleration slider | Before | Now |
|---|---|---|---|
| 0.1 (RViz default) | 0.1 (RViz default) | 2.83 s | 15.69 s |
| 1.0 | 0.1 | 2.83 s | 8.95 s |
| 0.1 | 1.0 | 2.83 s | 14.43 s |
| 1.0 | 1.0 | 2.83 s | 2.83 s |

Set both sliders to 1.0 to get the old speed back. If you change `MAX_STEP_RATE` in the
firmware, change `joint_limits.yaml` too.

**Never block in `read()` or `write()`.** They have 10 ms for everything. No `sleep`,
no waiting for an answer, no service calls. The current code is not strictly real-time
either (`encode()` allocates memory, and `write_all()` can wait 20 ms), which is
acceptable here because the firmware interpolates between setpoints.

**Units.** Radians in ROS and on the link, degrees inside the firmware, steps at the
motors. The conversions are in `handleFrame()` and `sendState()`.

**Received but unused.** The plugin gets `FLAG_WATCHDOG`, the encoder error codes
(`encoder_error_`) and the count of corrupted frames (`parser_.bad_frames`), but reports
none of them. They are easy diagnostics to add.

---

## 9. Rebuilding it yourself

Go from the motor up, and test each layer before the next.

**Step 1: one motor turns.** Generate pulses from a timer interrupt, with the speed set
from `loop()`. Check that 360° commanded gives 360° measured: this validates
`STEPS_PER_DEG`, signs included.

**Step 2: the protocol.** Write it once and share it. You need a start marker, a type,
a length and a checksum. Unit-test it on the PC with garbage and corrupted frames, as in
[`test_protocol.cpp`](../ros2_ws_robot/src/robot_hardware/test/test_protocol.cpp).

**Step 3: the firmware follows setpoints.** Add the control law, the speed and
acceleration limits, and the **watchdog from the first day**. Drive it from a small
Python script, without ROS.

**Step 4: a fake firmware.** Do this before the plugin. With
[`fake_firmware.py`](../ros2_ws_robot/src/robot_hardware/scripts/fake_firmware.py) you
can debug all of the ROS side without risking the arm.

**Step 5: the ros2_control plugin.** The minimum is:

```cpp
class MyRobot : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;  // check the URDF
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;   // open the link
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;    // command = state
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;  // stop safely
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
};
PLUGINLIB_EXPORT_CLASS(MyRobot, hardware_interface::SystemInterface)
```

And for ROS to find it:
- a `SHARED` library in `CMakeLists.txt`;
- `pluginlib_export_plugin_description_file(hardware_interface my_robot.xml)`;
- that XML file, with the class name and its base class;
- the same name in the URDF's `<plugin>` tag.

**Step 6: the controllers.** Start with `joint_state_broadcaster` alone and check that
RViz shows the right pose. Then add the trajectory controller and send one small move.

**Step 7: MoveIt.** Last. If step 6 works, only configuration is left. The controller
name and joints in `moveit_controllers.yaml` must match `ros2_controllers.yaml`.

### Five rules worth keeping

1. When control starts or restarts, the first command equals the current position.
2. Use NaN for "no value yet". Zero is a real position, and the arm would go there.
3. Each side detects the loss of the other: `state_timeout` on the PC, the watchdog on
   the Arduino.
4. The fast, regular work stays in the microcontroller. Linux may be late.
5. Validate the configuration at startup and refuse to run if it is wrong.

---

## 10. Debugging commands

Run everything without the robot, in two terminals:

```bash
ros2 run robot_hardware fake_firmware.py --link /tmp/ttyROBOT --log /tmp/robot.csv
```
```bash
ros2 launch prog_robot real_robot.launch.py serial_port:=/tmp/ttyROBOT
```

The CSV holds every setpoint received and every state sent. Other useful options are
`--dead-encoder 3` and `--hand-move`.

Is the hardware really active? (Trust this one, not `list_controllers`.)
```bash
ros2 control list_hardware_components
```

Which interfaces exist, and which are claimed by a controller?
```bash
ros2 control list_hardware_interfaces
```

All states, encoders included:
```bash
ros2 topic echo /dynamic_joint_states
```

Test the firmware's control loop and missed-step supervisor on the PC, from the root of
the repository:
```bash
arduino_code/host_test/run.sh
```

### Where to look for what

| To change... | Edit |
|---|---|
| Loop rate, controllers | `robot_moveit_config/config/ros2_controllers.yaml` |
| Interfaces, hardware parameters | `robot_moveit_config/config/Robot.ros2_control.xacro` |
| Serial messages | `protocol.hpp` **and** `protocol.h` |
| Pins, gear ratios, `KP_POS`, `ENCODER_GAIN`, limits | `arduino_code/robot_firmware/config.h` |
| Trajectory speed | `robot_moveit_config/config/joint_limits.yaml` |
| Obstacles | `prog_robot/config/scene.yaml` |
