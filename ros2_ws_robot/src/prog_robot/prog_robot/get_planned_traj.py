"""
Récupère la trajectoire plannifié (position, vitesse, acceleration) sur le topic /display_planned_path 

En cours de construction...

"""
import matplotlib.pyplot as plt
from prog_robot.fonctions import ang2Step
import numpy as np
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import DisplayTrajectory, RobotState, RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class getPlannedTraj(Node):

    def __init__(self):
        super().__init__("get_planned_traj")

        self.sub_traj = self.create_subscription(DisplayTrajectory, "/display_planned_path", self.callback, 10)

    def callback(self, data):
        traj_start = RobotState()
        traj_start.joint_state = data.trajectory_start.joint_state
        
        # print("\nSTART\n")
        # print(traj_start.joint_state)

        joint_trajectory = JointTrajectory()
        joint_trajectory.points = data.trajectory[0].joint_trajectory.points

        positions = []
        velocities = []
        accelerations = []
        time = []
        for point in joint_trajectory.points:
            positions.append(np.asarray(point.positions))
            velocities.append(np.asarray(point.velocities))
            accelerations.append(np.asarray(point.accelerations))
            time.append(point.time_from_start.sec + point.time_from_start.nanosec * 1e-9)
        positions = np.array(positions)
        velocities = np.array(velocities)
        accelerations = np.array(accelerations)

        traj_steps = []
        for i in range(len(time)):
            step = ang2Step(positions[i], "rad")
            traj_steps.append(np.asarray(step))
        traj_steps = np.array(traj_steps)

        self.plot_trajectory(time, positions, velocities, accelerations, traj_steps)
        

    def plot_trajectory(self, time, positions, velocities, accelerations, traj_steps):
        
        # Create a figure with three subplots for position, velocity, and acceleration
        fig, axs = plt.subplots(1, 4, figsize=(18, 6))  # One row, three columns
        fig.suptitle("Joint Trajectories")

        # Define the number of joints (6 for example)
        num_joints = positions.shape[1]

        # Colors for joints
        colors = plt.cm.viridis(np.linspace(0, 1, num_joints))  # Generate distinct colors

        # Plot position, velocity, and acceleration
        for i in range(num_joints):
            axs[0].plot(time, positions[:, i], label=f"Joint {i + 1}", color=colors[i])
            axs[1].plot(time, velocities[:, i], label=f"Joint {i + 1}", color=colors[i])
            axs[2].plot(time, accelerations[:, i], label=f"Joint {i + 1}", color=colors[i])
            axs[3].plot(time, traj_steps[:, i], label=f"Joint {i + 1}", color=colors[i])

        # Customize each subplot
        titles = ["Position (rad)", "Velocity (rad/s)", "Acceleration (rad/s²)", "Steps"]
        y_labels = ["Position (rad)", "Velocity (rad/s)", "Acceleration (rad/s²)", "Steps"]

        for i, ax in enumerate(axs):
            ax.set_title(titles[i])
            ax.set_xlabel("Time (s)")
            ax.set_ylabel(y_labels[i])
            ax.legend()
            ax.grid(True)

        plt.tight_layout(rect=[0, 0, 1, 0.95])  # Adjust layout to fit the title
        plt.show()





def main(args=None):
    rclpy.init(args=args)
    node = getPlannedTraj()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()