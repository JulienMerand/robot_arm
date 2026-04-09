# Ongoing project...

Delayed due to my PhD Thesis...


## 6 DoF Robot Arm - ROS2 Humble package

As a personnal project, I 3D printed and assembled a 6 DoF robot arm.
The base model is from [BCN3D](https://github.com/BCN3D/BCN3D-Moveo), to which I added the 6th joint.

<div style="display: flex;">
    <img src="/Images/Station.jpg" alt="Image 1" height="350">
    <img src="/Images/Robot.jpg" alt="Image 2" height="350">
</div>

Functionalities:
- Forward and Inverse Kinematics
- ROS2 (Humble) integration using MoveIt!
- Pick and Place using basic computer vision
- TicTacToe game: The robot plays autonomously against a human. 

Current Step:
- Adding positional encoders (magnetic) on each stepper motor.

Next Steps:
- Closed loop control
- Embedded AI: Imitation Learning (VLAs), Reinforcement Learning

<!--
Usefull commands:

MICRO AGENT PORT SERIE :
MicroXRCEAgent serial --dev /dev/ttyACM0 -b 115200

ROSBRIDGE_SERVER :
ros2 launch rosbridge_server rosbridge_websocket_launch.xml

FLUTTER SUR TELEPHONE:
adb tcpip 5555   (connecter en usb si erreur, puis enlever)
adb connect 192.168.1.44
-->
