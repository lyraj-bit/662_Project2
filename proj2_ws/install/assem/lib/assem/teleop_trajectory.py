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
STEP_SIZE = 0.01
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
            10
        )

        self.pose_trajectory = []

        self.current_joint_positions = None

        self.recording = False
        self.paused = False

        self.last_record_time = time.time()

        # Save terminal settings
        self.settings = termios.tcgetattr(sys.stdin)

    # --------------------------------------------------
    # Keyboard input
    # --------------------------------------------------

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

    # --------------------------------------------------
    # Joint state callback
    # --------------------------------------------------

    def joint_state_callback(self, msg):

        joint_positions = dict(zip(msg.name, msg.position))

        # Make sure all required joints exist
        if all(joint_name in joint_positions for joint_name in self.joint_names):

            q = [
                joint_positions[joint_name]
                for joint_name in self.joint_names
            ]

            self.current_joint_positions = np.array(q)

        # print(self.current_joint_positions)

    # --------------------------------------------------
    # Start recording
    # --------------------------------------------------

    def start_signal(self):

        if self.current_joint_positions is None:
            self.get_logger().warn("Waiting for joint states...")
            return

        self.recording = True
        self.paused = False

        self.pose_trajectory = []

        # Get current end-effector position using FK
        T_prev, T_current = fk(self.current_joint_positions)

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

    # --------------------------------------------------
    # Publish joint commands
    # --------------------------------------------------

    def publish_joint_positions(self, target_joint_angles):

        msg = Float64MultiArray()

        msg.data = np.asarray(
            target_joint_angles,
            dtype=float
        ).flatten().tolist()

        self.command_pub.publish(msg)

    # --------------------------------------------------
    # Publish trajectory
    # -------------------------------------------------- <-------------------NEED TO CHANGE TO SEND JOINT ANGLES INSTEAD OF CART. COORDS 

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

    # --------------------------------------------------
    # Control loop
    # --------------------------------------------------

    def control_loop(self):

        print("\nKeyboard control ready.")
        print("Press 'p' to start recording.")

        while rclpy.ok():

            # Process ROS callbacks
            rclpy.spin_once(self, timeout_sec=0.01)

            key = self.getKey()

            # ------------------------------------------
            # Wait for recording to start
            # ------------------------------------------

            if not self.recording:

                if key == 'p':
                    self.start_signal()

                continue

            # ------------------------------------------
            # Finish recording
            # ------------------------------------------

            if key == 'q':

                self.recording = False

                self.publish_trajectory()

                print("Recording finished.")

                break

            # ------------------------------------------
            # Pause/resume recording
            # ------------------------------------------

            if key == 'o':

                self.paused = not self.paused

                if self.paused:
                    print("Recording paused.")
                else:
                    print("Recording resumed.")

                continue

            if self.paused:
                continue

            # ------------------------------------------
            # Only process movement keys
            # ------------------------------------------

            if key not in ['w', 's', 'a', 'd', 'r', 'f']:
                continue

            # ------------------------------------------
            # Rate limiting
            # ------------------------------------------

            current_time = time.time()

            if current_time - self.last_record_time < RECORD_RATE:
                continue

            self.last_record_time = current_time

            # ------------------------------------------
            # Get current end-effector position using FK
            # ------------------------------------------

            T_prev, T_current = fk(self.current_joint_positions)

            pose = T_current[:3, 3].copy()

            print("Current end-effector position: ")
            print(pose)
            # ------------------------------------------
            # Apply keyboard movement
            # ------------------------------------------

            if key == 'w':
                pose[0] += STEP_SIZE
                

            elif key == 's':
                pose[0] -= STEP_SIZE

            elif key == 'd':
                pose[1] -= STEP_SIZE

            elif key == 'a':
                pose[1] += STEP_SIZE

            elif key == 'r':
                pose[2] += STEP_SIZE

            elif key == 'f':
                pose[2] -= STEP_SIZE

            # ------------------------------------------
            # Calculate IK
            # ------------------------------------------

            target_joint_angles, J = ik(self.current_joint_positions, pose)

            # ------------------------------------------
            # Publish joint commands
            # ------------------------------------------

            self.publish_joint_positions(target_joint_angles)

            T_prev, measured_T = fk(self.current_joint_positions)
            print(measured_T[0:3, 0:3], measured_T[0:3, 3])

            # ------------------------------------------
            # Store new target joint state
            # ------------------------------------------
            
            self.pose_trajectory.append(np.asarray(target_joint_angles, dtype=float).copy().tolist())

            print("Target joint angles:")
            print(target_joint_angles)


# ------------------------------------------------------
# Main
# ------------------------------------------------------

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