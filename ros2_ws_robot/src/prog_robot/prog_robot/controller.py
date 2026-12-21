"""
En cours de construction...

"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32MultiArray
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

class Controller(Node):
    
    def __init__(self):

        super().__init__('controller')      
        self.sub = self.create_subscription(Float32MultiArray, '/real_robot/debug/pid', self.callback, 10)
        self.sub_encoders = self.create_subscription(Int32MultiArray, '/real_robot/encoder_states', self.encoder_states_callback, 10)
        self.timer = self.create_timer(1.0, self.show_plot)
        
        self.cb_called = False
        self.printed = False

        # Plot setup
        self.time_data = []  # Timestamps
        self.angle_data = {
            'desired': [[] for _ in range(6)], 
            'measured': [[] for _ in range(6)], 
            'corrected': [[] for _ in range(6)]
        }
        self.start_time = self.get_clock().now().to_msg().sec  # Start time
        self.time_last_call = 0

        # Last code of each of the 5 encoders (0 = OK, see arduino_code/main/encoder.h).
        # Joint 6 has no encoder: its "measured" value is the desired one.
        self.encoder_states = [0] * 5

    def encoder_states_callback(self, msg: Int32MultiArray):
        """Store the encoder states and log when an encoder fails or comes back."""
        for i, (old, new) in enumerate(zip(self.encoder_states, msg.data)):
            if old == 0 and new != 0:
                self.get_logger().warn(f"Encoder J{i+1} not responding (code {new})")
            elif old != 0 and new == 0:
                self.get_logger().info(f"Encoder J{i+1} back")
        self.encoder_states = list(msg.data)

    def callback(self, data: Float32MultiArray):

        # Sent during a move only: {desired; measured; corrected}, 6 values each
        if len(data.data) != 18:
            return

        self.cb_called = True
        self.time_last_call = self.get_clock().now().to_msg().sec

        desiredAngles = data.data[:6]
        measuredAngles = list(data.data[6:12])
        correctedAngles = data.data[12:18]

        # A failed encoder sends its last good value: plot it as a gap instead
        for i, state in enumerate(self.encoder_states):
            if state != 0:
                measuredAngles[i] = float('nan')

        # Append to graph data
        current_time = self.get_clock().now().to_msg().sec - self.start_time
        self.time_data.append(current_time)
        self.fig = None

        for i in range(6):
            self.angle_data['desired'][i].append(desiredAngles[i])
            self.angle_data['measured'][i].append(measuredAngles[i])
            self.angle_data['corrected'][i].append(correctedAngles[i])

    def show_plot(self):
        """Update the graph at each frame."""
        time_condition = (self.get_clock().now().to_msg().sec - self.time_last_call) > 2
        if (self.cb_called) and (time_condition):
            # print(self.angle_data)
            # self.printed = True

            size = np.array(self.angle_data['desired']).shape[1]
            self.fig, axs = plt.subplots(2, 3)

            for i in range(6):

                desiredAngles_Ji = np.array(self.angle_data['desired'])[i]
                measuredAngles_Ji = np.array(self.angle_data['measured'])[i]
                correctedAngles_Ji = np.array(self.angle_data['corrected'])[i]

                time = np.linspace(0, (size-1)*0.1, size)

                axs[i//3, i%3].set_title(f"Joint {i+1}")
                axs[i//3, i%3].plot(time, desiredAngles_Ji, label="desired")
                axs[i//3, i%3].plot(time, measuredAngles_Ji, label="measured")
                axs[i//3, i%3].plot(time, correctedAngles_Ji, label="corrected")
                axs[i//3, i%3].legend()

            plt.tight_layout()    
            plt.show()

            # Reset variables
            self.cb_called = False
            self.angle_data = {
                'desired': [[] for _ in range(6)], 
                'measured': [[] for _ in range(6)], 
                'corrected': [[] for _ in range(6)]
            }

    def destroy_node(self):
        if self.fig:
            plt.close(self.fig)
        super().destroy_node()
    


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()