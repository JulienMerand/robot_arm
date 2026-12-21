"""Joint states of the ghost robot: the arm as measured by the encoders.

    ros2 run prog_robot encoder_ghost

Republishes /dynamic_joint_states (from joint_state_broadcaster) on
/ghost/joint_states, taking each joint's "encoder_position" when it has one,
and its "position" otherwise (J6, which has no encoder, the gripper, and a
joint whose encoder has not answered yet). An encoder that stops answering
keeps the last angle it gave (robot_hardware), so the ghost does not jump.
A robot_state_publisher in the "ghost" namespace turns this into the TF frames
ghost/..., shown in RViz as a transparent robot (real_robot.launch.py).

Motors powered, the ghost shows whether the arm keeps up with the commands
(missed steps); released, the arm itself already follows the encoders.
"""
import math

import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from sensor_msgs.msg import JointState


class EncoderGhost(Node):
    def __init__(self):
        super().__init__("encoder_ghost")
        self.publisher = self.create_publisher(JointState, "/ghost/joint_states", 10)
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self.on_state, 10)

    def on_state(self, msg):
        out = JointState()
        out.header.stamp = msg.header.stamp
        for name, values in zip(msg.joint_names, msg.interface_values):
            interfaces = dict(zip(values.interface_names, values.values))
            if "position" not in interfaces:
                continue  # GPIO (motors/enable)
            position = interfaces.get("encoder_position", math.nan)
            if not math.isfinite(position):
                position = interfaces["position"]
            out.name.append(name)
            out.position.append(position)
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = EncoderGhost()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
