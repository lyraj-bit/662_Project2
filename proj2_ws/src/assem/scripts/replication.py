#!/usr/bin/env python3

#Plan:
#Create publisher to post joint angles
#Create subscription that subscribes to odem to get pose
#When the user presses "s", start extracting x, y ,and z every some seconds from odem


import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import odometry  
import sys
import select
import tty
import termios
from pynput import keyboard

class Replicate(Node):

    def __init__(self):
        super().__init__('keyboard_control_node')

        self.joint_position_pub = self.create_publisher(Float64MultiArray, '/position_controller/commands', 10)
        self.traj_sub = self.create_subscription(Float64MultiArray, "/send_trajectory",self.replicate_traj, 10)

    def replicate_traj(self, msg):
        self.get_logger().info(f"Recieved trajectory")
        trajectory_list = msg.data
        #Iterate through trajectory and publish the joint angles of each recorded entry to the model. 
        for joint_config in trajectory_list:
            time.sleep(0.1)
            self.joint_position_pub.publish(joint_config)


def main(args=None):
    rclpy.init(args=args)
    node = Replicate()
    node.replicate_traj()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()