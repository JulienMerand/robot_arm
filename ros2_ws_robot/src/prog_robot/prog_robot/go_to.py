"""Move the arm to a named pose of the SRDF, planned by MoveIt.

    ros2 run prog_robot go_to ready
    ros2 run prog_robot go_to home      # before stopping the real robot

The poses are the <group_state> of the group robot_arm in
robot_moveit_config/config/Robot.srdf. MoveIt plans around the collision
objects that are in the planning scene at that moment.
Speed: --ros-args -p velocity_scaling:=0.1 -p acceleration_scaling:=0.1
"""
import sys
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

GROUP = "robot_arm"
TOLERANCE = 0.001  # rad
TIMEOUT_S = 30.0  # for move_group to answer


def named_poses(srdf):
    """Return {pose name: {joint: angle}} for the arm."""
    return {
        state.get("name"): {j.get("name"): float(j.get("value")) for j in state.findall("joint")}
        for state in ET.fromstring(srdf).findall("group_state")
        if state.get("group") == GROUP
    }


def error_name(code):
    for name in dir(type(MoveItErrorCodes)):  # the constants of the message
        if name.isupper() and getattr(MoveItErrorCodes, name) == code:
            return name
    return str(code)


class GoTo(Node):
    def __init__(self):
        super().__init__("go_to")
        self.velocity = self.declare_parameter("velocity_scaling", 1.0).value
        self.acceleration = self.declare_parameter("acceleration_scaling", 0.1).value
        self.srdf_client = self.create_client(GetParameters, "/move_group/get_parameters")
        self.move_client = ActionClient(self, MoveGroup, "/move_action")

    def read_srdf(self):
        if not self.srdf_client.wait_for_service(timeout_sec=TIMEOUT_S):
            return None
        future = self.srdf_client.call_async(GetParameters.Request(names=["robot_description_semantic"]))
        rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT_S)
        if not future.done() or not future.result().values:
            return None
        return future.result().values[0].string_value or None

    def go(self, pose_name):
        log = self.get_logger()
        srdf = self.read_srdf()
        if srdf is None or not self.move_client.wait_for_server(timeout_sec=TIMEOUT_S):
            log.error("move_group not found: is the robot launched?")
            return False
        poses = named_poses(srdf)
        if pose_name not in poses:
            log.error(f"No pose '{pose_name}' in the SRDF, only: {', '.join(poses)}")
            return False

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = GROUP
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = float(self.velocity)
        request.max_acceleration_scaling_factor = float(self.acceleration)
        request.start_state.is_diff = True  # from the current state
        request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=angle, weight=1.0,
                            tolerance_above=TOLERANCE, tolerance_below=TOLERANCE)
            for joint, angle in poses[pose_name].items()
        ])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        log.info(f"Moving to '{pose_name}'...")
        future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT_S)
        if not future.done() or not future.result().accepted:
            log.error("move_group did not accept the goal")
            return False
        future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, future)
        answer = future.result()
        code = answer.result.error_code.val
        if answer.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            log.error(f"Could not go to '{pose_name}': MoveIt error {error_name(code)}")
            return False
        log.info(f"The arm is in '{pose_name}'")
        return True


def main(args=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv if args is None else args)[1:]
    if len(argv) != 1 or argv[0].startswith("-"):
        print(__doc__)
        return 1
    rclpy.init(args=args)
    node = GoTo()
    try:
        ok = node.go(argv[0])
    except (KeyboardInterrupt, ExternalShutdownException):
        ok = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
