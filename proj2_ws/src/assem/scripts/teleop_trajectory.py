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

SPEED = 0.05            # tool speed, m/s (raise for faster jogging)
DT = 0.1                # seconds between commands while a key is held
FIRST_HOLD = 0.55       # covers the keyboard's delay before it auto-repeats
REPEAT_HOLD = 0.1       # stop this soon after the repeats stop
MAX_JOINT_STEP = 0.1    # rad per command; larger solutions are rejected

JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# tool-down starting pose (rad)
HOME = np.array([0.0, -np.pi / 4, np.pi / 2, -3 * np.pi / 4, -np.pi / 2, 0.0])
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

    def move(self, q_from, axis, direction):
        """Command one small step from q_from. Returns the new target or None."""
        pose = fk(q_from)[2][:3, 3].copy()
        pose[axis] += direction * SPEED * DT
        target, reached = ik(q_from, pose)

        if not reached or np.max(np.abs(target - q_from)) > MAX_JOINT_STEP:
            print('Rejected: unreachable or too big a jump')
            return None

        msg = JointTrajectory(joint_names=JOINT_NAMES)
        point = JointTrajectoryPoint(positions=target.tolist())
        # longer than DT, so the arm is still moving when the next command arrives
        point.time_from_start.nanosec = int(2 * DT * 1e9)
        msg.points = [point]
        self.command_pub.publish(msg)

        if self.recording:
            self.trajectory.append(target.tolist())
        return target

    def control_loop(self):
        print('Hold w/s: x  a/d: y  r/f: z  |  p: record  o: pause  q: finish')

        active = None     # movement key currently held
        q_cmd = None      # last commanded joint target
        hold_until = 0.0
        next_step = 0.0

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)

            # read everything typed since the last pass, so nothing piles up
            while select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
                now = time.time()
                if key in MOVES:
                    hold_until = now + (REPEAT_HOLD if key == active else FIRST_HOLD)
                    active = key
                elif key == 'p':
                    if not self.trajectory:
                        self.trajectory.append(self.q.tolist())  # starting pose
                    self.recording = True
                    print('Recording')
                elif key == 'o':
                    self.recording = False
                    print('Paused')
                elif key == 'q':
                    self.finish()
                    return

            now = time.time()
            if active and now > hold_until:
                active, q_cmd = None, None
            elif active and now >= next_step:
                start = self.q if q_cmd is None else q_cmd
                q_cmd = self.move(start, *MOVES[active])
                next_step = now + DT

            time.sleep(0.005)

    def finish(self):
        if self.trajectory:
            for i in range(len(self.trajectory)):
                self.trajectory[i][0] = self.trajectory[i][0] + np.pi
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