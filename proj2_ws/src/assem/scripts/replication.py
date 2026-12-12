#!/usr/bin/env python3
import csv
 
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
 
JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
 
APPROACH_TIME = 5.0   # seconds to reach the first point
MIN_STEP_TIME = 0.1   # seconds between points (matches teleop DT)
MAX_SPEED = 0.5       # rad/s
 
 
class Replicate(Node):
 
    def __init__(self):
        super().__init__('ur_replicate')
        controller = self.declare_parameter(
            'controller', 'scaled_joint_trajectory_controller').value
        self.command_pub = self.create_publisher(
            JointTrajectory, f'/{controller}/joint_trajectory', 10)
        self.create_subscription(
            Float64MultiArray, '/send_trajectory', self.replicate, 10)
 
    def replicate(self, msg):
        points = np.array(msg.data).reshape(-1, 6)
 
        with open('trajectory.csv', 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(JOINT_NAMES)
            writer.writerows(points.tolist())
 
        input(f'{len(points)} points saved. Clear the area, then press Enter to move...')
 
        traj = JointTrajectory(joint_names=JOINT_NAMES)
        t = APPROACH_TIME
        for i, q in enumerate(points):
            if i > 0:
                t += max(MIN_STEP_TIME, np.max(np.abs(q - points[i - 1])) / MAX_SPEED)
            point = JointTrajectoryPoint(positions=q.tolist())
            point.time_from_start.sec = int(t)
            point.time_from_start.nanosec = int((t % 1) * 1e9)
            traj.points.append(point)
        self.command_pub.publish(traj)
 
 
def main(args=None):
    rclpy.init(args=args)
    node = Replicate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 