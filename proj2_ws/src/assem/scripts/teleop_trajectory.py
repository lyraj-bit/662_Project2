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

# Define step_size and rate of data collection
STEP_SIZE = 0.5
RECORD_RATE = 0.1

class KeyboardControlNode(Node):

    def __init__(self):
        super().__init__('keyboard_control_node')

        self.joint_position_pub = self.create_publisher(Float64MultiArray, '/position_controller/commands', 10)
        self.joint_position_pub = self.create_publisher(Float64MultiArray, '/send_trajectory', 10)
        self.odem_sub = self.create_subscription(OdometryPlugin, "/odem",self.start_signal, 10)
        self.timer = self.create_timer(RECORD_RATE, self.start_signal)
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

    def record_data(self, msg):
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
        self.get_logger().info(self.msg)
        pose = [msg.data.x, msg.data.y, msg.data.z]

        joint_positions = Float64MultiArray()
        while True:
            key = self.getKey()
            if key is not None:
                pose = [msg.data.x, msg.data.y, msg.data.z]
                if key == 'q':  # Quit
                    #run ik on pose so robot can configure itself on the blank canvas
                    joint_positions.data =[joint_one,joint_five, joint_four, joint_six, elbow_joint, shoulder_joint]
                    self.joint_position_pub.publish(joint_positions)
                    break
                elif key == 'w':  # Forward
                    pose[0] += STEP_SIZE
                elif key == 's':  # Reverse
                    pose[0]-= STEP_SIZE
                elif key == 'd':  # Right
                    pose[1] -= STEP_SIZE
                elif key == 'a':  # Left
                    pose[1] += STEP_SIZE 
                elif key == 'p':
                    self.timer.cancel()
                    self.start_signal()
                #Here add the math to get joints configs and store in variables
                #-
                #-
                #-
                #-
                #-
                # Publish the twist message
                joint_positions.data =[joint_one,joint_five, joint_four, joint_six, elbow_joint, shoulder_joint]
                self.joint_position_pub.publish(joint_positions)



    def start_signal(self):
        key = self.getKey()
        if key is not None:
            if key == 's':  # Start recording
                self.timer.reset()
                self.record_data()

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControlNode()
    node.run_keyboard_control()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()