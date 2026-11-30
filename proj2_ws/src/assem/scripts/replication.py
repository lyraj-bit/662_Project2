#!/usr/bin/env python3

#Plan:
#Create publisher to post joint angles
#Create subscription that subscribes to odem to get pose
#When the user presses "s", start extracting x, y ,and z every some seconds from odem


import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from odometry import OdometryPlugin
import sys
import select
import tty
import termios
from pynput import keyboard

# Define key codes
STEP_SIZE = 0.5

class Replicate(Node):

    def __init__(self):
        super().__init__('keyboard_control_node')

        self.joint_position_pub = self.create_publisher(Float64MultiArray, '/position_controller/commands', 10)
        self.traj_sub = self.create_subscription(Float64MultiArray, "/send_trajectory",self.replicate_traj, 10)

    def replicate_traj(self, msg.data):
        trajectory_list = msg.data
        #Iterate every (x,y,z)
        for pose in trajectory_list:
            pose_x = pose[0]
            pose_y = pose[1]
            pose_z = pose[2]
            #Here add the math to get joints configs and store in variables
            #-
            #-
            #-
            #-
            #-
            joint_positions =['joint_one', 'shoulder_joint', 'elbow_joint', 'joint_four', 'joint_five', 'joint_six']
            self.joint_position_pub.publish(joint_positions)


def main(args=None):
    rclpy.init(args=args)
    node = Replicate()
    node.run_keyboard_control()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()