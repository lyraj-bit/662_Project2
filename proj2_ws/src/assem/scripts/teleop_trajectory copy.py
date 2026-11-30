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
# import odometry
import sys
import select
import tty
import termios
import numpy as np
from pynput import keyboard
import time
from robot_kinematics import fk, ik

# Define step_size and rate of data collection
STEP_SIZE = 0.01
RECORD_RATE = 0.1

class KeyboardControlNode(Node):

    def __init__(self):

        super().__init__('keyboard_control_node')

        self.joint_names = ['joint_one', 'shoulder_joint', 'elbow_joint', 'joint_four', 'joint_five', 'joint_six']

        #joint position controller publisher
        self.command_pub = self.create_publisher(Float64MultiArray, '/position_controller/commands', 10)

        # sends final trajectory to replication.py
        self.trajectory_pub = self.create_publisher(Float64MultiArray, '/send_trajectory', 10)

        #joint state subscriber
        self.joint_sub = self.create_subscription(JointState, "/joint_states",self.joint_state_callback, 10)

        self.pose_trajectory = []
        self.settings = termios.tcgetattr(sys.stdin)

    def getKey(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''

        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    # set current joint state when 
    def joint_state_callback(self, msg):

        joint_positions = dict(zip(msg.name, msg.position))

        q = [
            joint_positions[joint_name]
            for joint_name in self.joint_names
        ]

        self.current_joint_positions = np.array(q)

    def record_data(self):
        self.msg_intro = """
        Control the Model!
        ---------------------------
        To start recording, press "s".
        Then, move around using following keys:
            w
        a    s    d
        p: Pause recording
        q : Finalize recording
        """
        # self.get_logger().info(self.msg)
        # pose = [msg.data.x, msg.data.y, msg.data.z]


        joint_positions = Float64MultiArray()

        while True:
            time.sleep(0.1)
            key = self.getKey()
            if key is not None:
                #fk on joint angles q (x, y, z, r, p, y)
                pose = fk(self.current_joint_positions)
                self.pose_trajectory.append(pose)

                if key == 'q':  # Quit
                    #run ik on pose so robot can configure itself on the blank canvas
                    # joint_positions.data = [joint_one,joint_five, joint_four, joint_six, elbow_joint, shoulder_joint]
                    self.trajectory_pub.publish(joint_positions)
                    break
                elif key == 'w':  # Forward
                    pose[0] += STEP_SIZE
                elif key == 's':  # Reverse
                    pose[0]-= STEP_SIZE
                elif key == 'd':  # Right
                    pose[1] -= STEP_SIZE
                elif key == 'a':  # Left
                    pose[1] += STEP_SIZE 
                elif key == 'o': # pause recording
                    self.timer.reset()
                    self.start_signal()

                #Here add the math to get joints configs and store in variables
                target_joint_angles = ik(self.current_joint_positions, pose)

                # Publish the twist message
                joint_positions.data = target_joint_angles
                self.command_pub.publish(target_joint_angles)

    def start_signal(self):
        print("press 'p'")
        key = self.getKey()
        if key is not None:
            if key == 'p':  # Start recording
                self.timer.cancel()
                self.record_data()

def main(args=None):

    rclpy.init(args=args)
    node = KeyboardControlNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()