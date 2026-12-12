#!/usr/bin/env python3
import sys
import select
import termios
import time
import tty

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_kinematics import fk, ik

STEP_SIZE = 0.02        # metres per key press
MOVE_TIME = 0.5         # seconds per step
MAX_JOINT_STEP = 0.35   # rad; larger solutions are rejected

JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# tool-down starting pose (rad)
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
HOME_TIME = 5           # seconds

# key: (axis, direction) in the UR base frame
MOVES = {'w': (0, 1), 's': (0, -1), 'a': (1, 1), 'd': (1, -1),
         'r': (2, 1), 'f': (2, -1)}


class KeyboardControlNode(Node):

    def __init__(self):
        super().__init__('ur_teleop')
        controller = self.declare_parameter(
            'controller', 'scaled_joint_trajectory_controller').value
        self.command_pub = self.create_publisher(
            JointTrajectory, f'/{controller}/joint_trajectory', 10)
        self.trajectory_pub = self.create_publisher(
            Float64MultiArray, '/send_trajectory', 10)
        self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 1)
        self.q = None
        self.recording = False
        self.trajectory = []

    def joint_state_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(n in positions for n in JOINT_NAMES):
            self.q = np.array([positions[n] for n in JOINT_NAMES])

    def go_home(self):
        print('Waiting for joint states and controller...')
        while (rclpy.ok() and (self.q is None
               or self.command_pub.get_subscription_count() == 0)):
            rclpy.spin_once(self, timeout_sec=0.1)

        input('Press Enter to move to the start pose (check the area is clear)...')

        msg = JointTrajectory(joint_names=JOINT_NAMES)
        point = JointTrajectoryPoint(positions=HOME.tolist())
        point.time_from_start.sec = HOME_TIME
        msg.points = [point]
        self.command_pub.publish(msg)

        deadline = time.time() + 6 * HOME_TIME  # Gazebo can run slowly
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if np.max(np.abs(self.q - HOME)) < 0.01:
                print('At start pose')
                return True
        print('Did not reach the start pose. Check the active controller.')
        return False

    def move(self, axis, direction):
        pose = fk(self.q)[2][:3, 3].copy()
        pose[axis] += direction * STEP_SIZE
        target, reached = ik(self.q, pose)

        if not reached or np.max(np.abs(target - self.q)) > MAX_JOINT_STEP:
            print('Rejected: unreachable, too big a jump, or tool not pointing down')
            return

        msg = JointTrajectory(joint_names=JOINT_NAMES)
        point = JointTrajectoryPoint(positions=target.tolist())
        point.time_from_start.nanosec = int(MOVE_TIME * 1e9)
        msg.points = [point]
        self.command_pub.publish(msg)

        end = time.time() + MOVE_TIME
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

        if self.recording:
            self.trajectory.append(target.tolist())
        print('Tool position:', np.round(fk(self.q)[2][:3, 3], 4))

    def control_loop(self):
        print('w/s: x  a/d: y  r/f: z  p: record  o: pause  q: finish')

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)
            if not select.select([sys.stdin], [], [], 0.1)[0]:
                continue
            key = sys.stdin.read(1)

            if key == 'p':
                if not self.trajectory:
                    self.trajectory.append(self.q.tolist())  # starting pose
                self.recording = True
                print('Recording')
            elif key == 'o':
                self.recording = False
                print('Paused')
            elif key == 'q':
                break
            elif key in MOVES:
                self.move(*MOVES[key])
                # drop key repeats so the arm stops when you let go
                termios.tcflush(sys.stdin, termios.TCIFLUSH)

        if self.trajectory:
            data = np.asarray(self.trajectory).flatten().tolist()
            self.trajectory_pub.publish(Float64MultiArray(data=data))
            print(f'Published {len(self.trajectory)} points')
            time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControlNode()
    settings = termios.tcgetattr(sys.stdin)
    try:
        if node.go_home():
            termios.tcflush(sys.stdin, termios.TCIFLUSH)
            tty.setcbreak(sys.stdin.fileno())
            node.control_loop()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()