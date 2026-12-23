"""Release or power the motors of the real robot.

    ros2 run prog_robot motors release   # cut the current: the arm can be moved by hand
    ros2 run prog_robot motors hold      # power the motors again, where the arm is now
    ros2 run prog_robot motors zero      # the arm is in its home pose: every joint is at 0 here

release stops the trajectory controller first, so that nothing commands the arm
while it is moved by hand. hold powers the motors (the firmware takes the joint
positions back from the encoders), then restarts the trajectory controller,
which holds the arm where it is.

zero is for an arm put back in its home pose by hand (release, move it, zero): it
powers the motors and takes every joint to 0, J6 included, as a launch does. It
asks for a confirmation: nothing can detect a wrong home pose.

Careful: released, the arm falls if gravity can move it. Hold it.
"""
import sys
import time

import rclpy
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import SwitchController
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

ARM_CONTROLLER = "robot_arm_controller"
TIMEOUT_S = 3.0
ZERO_TIMEOUT_S = 4.0  # robot_hardware waits up to 2.5 s for the encoders and the firmware


class Motors(Node):
    def __init__(self):
        super().__init__("motors")
        self.enabled = None
        self.zeroed = None
        self.publisher = self.create_publisher(Float64MultiArray, "/motors_controller/commands", 10)
        self.switch_client = self.create_client(SwitchController, "/controller_manager/switch_controller")
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self.on_state, 10)

    def on_state(self, msg):
        for name, values in zip(msg.joint_names, msg.interface_values):
            if name == "motors":
                for interface, value in zip(values.interface_names, values.values):
                    if interface == "enable":
                        self.enabled = value > 0.5
                    elif interface == "zero":
                        self.zeroed = value > 0.5

    def spin_until(self, condition, timeout=TIMEOUT_S):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def switch(self, activate=(), deactivate=()):
        if not self.switch_client.wait_for_service(timeout_sec=TIMEOUT_S):
            self.get_logger().error("controller_manager not found: is real_robot.launch.py running?")
            return False
        request = SwitchController.Request()
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        request.strictness = SwitchController.Request.BEST_EFFORT
        future = self.switch_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT_S)
        if not future.done() or not future.result().ok:
            self.get_logger().error("Could not switch %s" % ARM_CONTROLLER)
            return False
        return True

    def connected(self):
        if self.spin_until(lambda: self.enabled is not None and self.zeroed is not None):
            return True
        self.get_logger().error(
            "No motors state on /dynamic_joint_states: is the real robot running "
            "(not the simulation)?")
        return False

    def command(self, enable, zero, condition, timeout=TIMEOUT_S):
        """Publish the command until the robot reports the change."""
        msg = Float64MultiArray(data=[1.0 if enable else 0.0, 1.0 if zero else 0.0])
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.publisher.publish(msg)
            if self.spin_until(condition, timeout=0.2):
                return True
        return False

    def set_motors(self, on):
        if not self.connected():
            return False
        if self.command(on, False, lambda: self.enabled == on):
            return True
        self.get_logger().error("The robot did not report the motors %s" % ("powered" if on else "released"))
        return False

    def release(self):
        if not self.switch(deactivate=[ARM_CONTROLLER]):
            return False
        if not self.set_motors(False):
            return False
        self.get_logger().info("Motors released: the arm can be moved by hand")
        return True

    def hold(self):
        if not self.set_motors(True):
            return False
        time.sleep(0.2)  # let the position taken from the encoders arrive
        if not self.switch(activate=[ARM_CONTROLLER]):
            return False
        self.get_logger().info("Motors powered, %s holds the arm" % ARM_CONTROLLER)
        return True

    def zero(self):
        if not self.connected():
            return False
        try:
            answer = input("Is the arm in its HOME pose (every joint at 0, J6 too)? [y/N] ")
        except EOFError:
            answer = ""
        if answer.strip().lower() not in ("y", "yes"):
            self.get_logger().info("Nothing changed")
            return False
        # Else the controller would bring the arm back to the position it had before the zero
        if not self.switch(deactivate=[ARM_CONTROLLER]):
            return False
        # Powered and zeroed by the same command: no setpoint is sent in between
        done = self.command(True, True, lambda: self.zeroed, timeout=ZERO_TIMEOUT_S)
        self.command(True, False, lambda: not self.zeroed)  # ready for the next request
        if not done:
            self.get_logger().error(
                "No zero taken (the launch's terminal says why). %s stays stopped: "
                "do not move the arm with MoveIt, launch again" % ARM_CONTROLLER)
            return False
        if not self.switch(activate=[ARM_CONTROLLER]):
            return False
        self.get_logger().info("Every joint is at 0 here, %s holds the arm" % ARM_CONTROLLER)
        return True


def main(args=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv if args is None else args)[1:]
    if len(argv) != 1 or argv[0] not in ("release", "hold", "zero"):
        print(__doc__)
        return 1
    rclpy.init(args=args)
    node = Motors()
    try:
        ok = {"release": node.release, "hold": node.hold, "zero": node.zero}[argv[0]]()
    except KeyboardInterrupt:
        ok = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
