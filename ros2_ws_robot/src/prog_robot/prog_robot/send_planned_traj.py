"""
Récupère la trajectoire plannifié (position, vitesse, acceleration) sur le topic /display_planned_path 

En cours de construction...

"""
import matplotlib.pyplot as plt
from prog_robot.fonctions import ang2Step, rad2deg
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatusArray
from moveit_msgs.msg import DisplayTrajectory, RobotState, RobotTrajectory
from moveit_msgs.action import ExecuteTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Int32MultiArray, String, Float32MultiArray



class sendPlannedTraj(Node):

    def __init__(self):
        super().__init__("send_planned_traj")

        self.sub_traj = self.create_subscription(DisplayTrajectory, "/display_planned_path", self.traj_callback, 10)
        self.pub_traj = self.create_publisher(Float32MultiArray, "/real_robot/traj", 10)
        self.pub_gripper = self.create_publisher(Int32MultiArray, "/real_robot/gripper", 10)
        self.sub_action = self.create_subscription(GoalStatusArray, '/execute_trajectory/_action/status', self.callback_execute_traj, 10)
        self.sub_status = self.create_subscription(String, '/real_robot/status', self.status_callback, 10)
        
        # State variables
        self.robot_ready = True
        self.chunk_queue = []
        self.max_chunk_size = 500  # Define max chunk size based on Arduino's capacity
        self.traj = None
        self.traj_type = None

    def traj_callback(self, data: DisplayTrajectory):
        # Check the joint names to differentiate between gripper and robot
        if "Servo Joint" in data.trajectory[0].joint_trajectory.joint_names:
            self.get_logger().info("This trajectory is for the gripper.")
            # Process gripper trajectory
            self.traj_type = "GRIPPER"
            self.process_gripper_traj(data.trajectory[0].joint_trajectory)
        elif "Joint1" in data.trajectory[0].joint_trajectory.joint_names:
            self.get_logger().info("This trajectory is for the robot arm.")
            # Process robot arm trajectory
            self.traj_type = "ROBOT"
            self.process_robot_traj(data.trajectory[0].joint_trajectory)
        else:
            print("Unknown trajectory type.")

    def process_gripper_traj(self, joint_trajectory: JointTrajectory):
        positions = []
        for point in joint_trajectory.points:
            positions.append(np.asarray(point.positions))
        positions = np.array(positions)
        # Convert into degrees
        temp = [round((float(k) + np.pi) * 180 / np.pi) for k in positions]
        gripper_angles = []
        for val in temp:
            if val not in gripper_angles:
                gripper_angles.append(int(val))

        # Split trajectory data into manageable chunks.
        self.chunk_queue = [
            gripper_angles[i:i + self.max_chunk_size] for i in range(0, len(gripper_angles), self.max_chunk_size)
        ]
        self.get_logger().info(f'Prepared {len(self.chunk_queue)} chunks for publishing.')
        self.get_logger().info("Waiting for ExecuteTrajectory actions...")

    def process_robot_traj(self, joint_trajectory: JointTrajectory):
        # Get joints positions
        positions = []
        time = []
        for point in joint_trajectory.points:
            positions.append(np.asarray(point.positions))
            time.append(point.time_from_start.sec + point.time_from_start.nanosec * 1e-9)
        positions = np.array(positions)
        # Convert angles into steps
        self.traj = []
        for i in range(len(time)):
            # step = ang2Step(positions[i], "rad")
            deg = rad2deg(positions[i])
            self.traj.append(np.round(np.asarray(deg), 1))
        # Split trajectory data into manageable chunks.
        flat_traj = np.array(self.traj).flatten().tolist()
        self.chunk_queue = [
            flat_traj[i:i + self.max_chunk_size] for i in range(0, len(flat_traj), self.max_chunk_size)
        ]
        self.get_logger().info(f'Prepared {len(self.chunk_queue)} chunks for publishing.')
        self.get_logger().info("Waiting for ExecuteTrajectory actions...")

    def send_next_chunk(self):
        """Send the next chunk in the queue if the robot is ready."""
        print(self.chunk_queue)
        if self.robot_ready and self.chunk_queue:
            chunk = self.chunk_queue.pop(0)
            if self.traj_type == "ROBOT":
                pub_msg = Float32MultiArray()
                pub_msg.data = chunk
                self.pub_traj.publish(pub_msg)
            else:
                pub_msg = Int32MultiArray()
                pub_msg.data = chunk
                self.pub_gripper.publish(pub_msg)
            self.get_logger().info(f'Published chunk of size {len(chunk)}. Remaining chunks: {len(self.chunk_queue)}')
            self.robot_ready = False  # Wait for confirmation again
        elif not self.chunk_queue:
            self.get_logger().info('All chunks have been published.')

    def status_callback(self, msg: String):
        """Callback to handle robot status messages."""
        if msg.data == "OK: Robot moved":
            self.robot_ready = True
            self.send_next_chunk()

    def callback_execute_traj(self, data: GoalStatusArray):
        """Read the status on the ExecuteTrajectory action and proceed accordingly."""
        latest_status = data.status_list[-1].status
        self.get_logger().info(f"Received action with status: {latest_status}.")
        if latest_status == 2:
            self.send_next_chunk()
        elif latest_status == 4:
            self.get_logger().info("Done !")


def main(args=None):
    rclpy.init(args=args)
    node = sendPlannedTraj()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()