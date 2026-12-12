
#!/usr/bin/env python3

import time
import numpy as np
import rclpy
import csv
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import sys
import select
import tty
import termios
from pynput import keyboard

class Replicate(Node):

    def __init__(self):
        super().__init__('keyboard_control_node')

        self.joint_position_pub = self.create_publisher(
            Float64MultiArray, '/position_controller/commands', 10)

        self.traj_sub = self.create_subscription(
            Float64MultiArray, "/send_trajectory", self.replicate_traj, 10)

    def replicate_traj(self, msg):
        self.get_logger().info('Received trajectory')

        data_list = msg.data.tolist()
        trajectory_list = [
            data_list[i : i + 6] for i in range(0, len(data_list), 6)
        ]

        print("First entry")
        print(trajectory_list[0])

        for i in range(len(trajectory_list)):
            trajectory_list[i][0] = np.sum([
                trajectory_list[i][0], np.pi
            ])

        print("After entry")
        print(trajectory_list[0])

        # Save trajectory to CSV
        with open('trajectory.csv', mode='w', newline='') as file:
            writer = csv.writer(file)

            # Write column headers
            writer.writerow([
                'Joint 1', 'Joint 2', 'Joint 3',
                'Joint 4', 'Joint 5', 'Joint 6'
            ])

            # Write each joint configuration
            writer.writerows(trajectory_list)

        self.get_logger().info('Trajectory saved to trajectory.csv')

        # Publish trajectory to robot
        for joint_config in trajectory_list:
            time.sleep(0.4)

            print("Joint")
            print(joint_config)

            self.joint_position_pub.publish(
                Float64MultiArray(data=joint_config)
            )


def main(args=None):
    rclpy.init(args=args)
    node = Replicate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
