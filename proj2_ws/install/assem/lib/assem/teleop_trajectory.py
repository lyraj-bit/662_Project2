#!/usr/bin/env python3

# Plan:
# Create publisher to post joint angles
# Create subscription to joint states
# When user presses 'p', start recording
# Move end effector using keyboard and record XYZ positions

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

import sys
import select
import tty
import termios

import numpy as np
import time

from robot_kinematics import fk, ik

# Define step_size and rate of data collection
STEP_SIZE = 0.05
RECORD_RATE = 0.1


class KeyboardControlNode(Node):

    def __init__(self):

        super().__init__('keyboard_control_node')

        self.joint_names = [
            'joint_one',
            'shoulder_joint',
            'elbow_joint',
            'joint_four',
            'joint_five',
            'joint_six'
        ]

        # Joint position controller publisher
        self.command_pub = self.create_publisher(
            Float64MultiArray,
            '/position_controller/commands',
            10
        )

        # Sends final trajectory to replication.py
        self.trajectory_pub = self.create_publisher(
            Float64MultiArray,
            '/send_trajectory',
            10
        )

        # Joint state subscriber
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            1
        )

        self.pose_trajectory = []

        self.current_joint_positions = []

        self.recording = False
        self.paused = False

        self.last_record_time = time.time()

        # Save terminal settings
        self.settings = termios.tcgetattr(sys.stdin)

    # keyboard input
    def getKey(self):

        tty.setraw(sys.stdin.fileno())

        try:
            rlist, _, _ = select.select([sys.stdin], [], [], 0.1)

            if rlist:
                key = sys.stdin.read(1)
            else:
                key = ''

        finally:
            termios.tcsetattr(
                sys.stdin,
                termios.TCSADRAIN,
                self.settings
            )

        return key

    # store joint state locally when topic is published
    def joint_state_callback(self, msg):

        joint_positions = dict(zip(msg.name, msg.position))

        # Make sure all required joints exist
        if all(joint_name in joint_positions for joint_name in self.joint_names):

            q = [
                joint_positions[joint_name]
                for joint_name in self.joint_names
            ]

            self.current_joint_positions = np.array(q)

        # print("JS Callback - Updating Joint States:")
        # print(self.current_joint_positions)

    # record trajectory to be redrawn
    def start_signal(self):

        if len(self.current_joint_positions) != 6:
            self.get_logger().warn("Waiting for joint states...")
            return

        self.recording = True
        self.paused = False

        self.pose_trajectory = []

        # Get current end-effector position using FK
        T_base, T_prev, T_current = fk(self.current_joint_positions)

        print(T_current)

        # Store joint angles as pose
        self.pose_trajectory.append(self.current_joint_positions.copy().tolist()) 

        self.last_record_time = time.time()

        print("\nRecording started!")
        print("w: Move forward")
        print("s: Move backward")
        print("a: Move left")
        print("d: Move right")
        print("r: Move up") # <-------------------------------------------IMPLEMENT VERTICAL MOTION KEYS
        print("f: Move down")
        print("o: Pause/resume recording")
        print("q: Finish recording")

    # send commanded joint states q to controller
    def publish_joint_positions(self, target_joint_angles):

        msg = Float64MultiArray()

        msg.data = np.asarray(
            target_joint_angles,
            dtype=float
        ).flatten().tolist()

        self.command_pub.publish(msg)

    # publish recorded trajectory
    def publish_trajectory(self):

        msg = Float64MultiArray()

        msg.data = np.asarray(
            self.pose_trajectory,
            dtype=float
        ).flatten().tolist()

        self.trajectory_pub.publish(msg)

        self.get_logger().info(
            f"Published trajectory containing "
            f"{len(self.pose_trajectory)} points."
        )

    # determines current position, waits for movement command, increments position, retrieves new q
    def control_loop(self):

        print("\nKeyboard control ready.")
        print("Press 'p' to start recording.")

        while rclpy.ok():

            # Process ROS callbacks
            rclpy.spin_once(self, timeout_sec=0.01)

            key = self.getKey()

            # start recording
            if not self.recording:

                if key == 'p':
                    self.start_signal()

                    T_base, T_prev, T_current = fk(self.current_joint_positions)
                    print("Transform Matrices")
                    for T in T_prev:
                        print("\n")
                        print(T)
                    print("\n")
                    print(T_current)

                continue

            # stop recording
            if key == 'q':

                self.recording = False

                self.publish_trajectory()

                print("Recording finished.")

                break

            # pause recording
            if key == 'o':

                self.paused = not self.paused

                if self.paused:
                    print("Recording paused.")
                else:
                    print("Recording resumed.")

                continue

            if self.paused:
                continue


            if key not in ['w', 's', 'a', 'd', 'r', 'f']:
                continue

            # limit input rate
            current_time = time.time()

            if current_time - self.last_record_time < RECORD_RATE:
                continue

            self.last_record_time = current_time

            # get current end effector position w/ fk
            T_base, T_prev, T_current = fk(self.current_joint_positions)

            # for T in T_prev:
            #     print("Transform Matrix")
            #     print(T)

            pose = T_current[:3, 3].copy()

            print("Current end-effector position:\n")
            for coord in pose:
                print(coord)
            print("\n")

            # increment position based on keyboard input
            if key == 'w':
                pose[0] += STEP_SIZE
                print("New target end-effector position:\n")
                for coord in pose:
                    print(coord)

            elif key == 's':
                pose[0] -= STEP_SIZE
                print("New target end-effector position:\n")
                for coord in pose:
                    print(coord)

            elif key == 'd':
                pose[1] -= STEP_SIZE
                print("New target end-effector position:\n")
                for coord in pose:
                    print(coord)

            elif key == 'a':
                pose[1] += STEP_SIZE
                print("New target end-effector position:\n")
                for coord in pose:
                    print(coord)
                    
            elif key == 'r':
                pose[2] += STEP_SIZE
                print("New target end-effector position:\n")
                for coord in pose:
                    print(coord)

            elif key == 'f':
                pose[2] -= STEP_SIZE
                print("New target end-effector position:\n")
                for coord in pose:
                    print(coord)

            # get target joint angles with ik
            target_joint_angles, J = ik(self.current_joint_positions, pose)

            print("\nTarget joint angles:")
            print(target_joint_angles)

            # publish target joint angles
            self.publish_joint_positions(target_joint_angles)

            # wait for robot to move and process state callbacks
            wait_start = time.time()

            while time.time() - wait_start < 0.03:
                rclpy.spin_once(self, timeout_sec=0.01)

            T_base, T_prev, measured_T = fk(self.current_joint_positions)
            # print(measured_T[0:3, 0:3], measured_T[0:3, 3])
            coords = measured_T[0:3, 3].copy()

            # store in trajectory list
            self.pose_trajectory.append(np.asarray(target_joint_angles, dtype=float).copy().tolist())

            print("\nNew joint angles:")
            print(self.current_joint_positions)

            print("\nNew Measured end-effector position")
            for coord in coords:
                print(coord)
            print("\n\n\n")

def main(args=None):

    rclpy.init(args=args)

    node = KeyboardControlNode()

    try:
        node.control_loop()

    except KeyboardInterrupt:
        pass

    finally:

        # Restore terminal settings
        termios.tcsetattr(
            sys.stdin,
            termios.TCSADRAIN,
            node.settings
        )

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()