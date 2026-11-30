#!/usr/bin/env python3
"""Teleop IK node: Cartesian velocity in -> joint position commands out.

Subscribes : /teleop/cmd_vel (geometry_msgs/Twist, linear.xyz used, base frame)
             /joint_states   (only to find the starting pose)
Publishes  : /position_controller/commands (std_msgs/Float64MultiArray)

Sequence: wait for /joint_states -> smooth joint-space move to HOME (pen down)
          -> keyboard teleop with the pen held vertical.

Run (sim):  ros2 run assem teleop_ik_node.py --ros-args -p use_sim_time:=true
"""

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from proj2_ws.src.assem.scripts.unused.ur5_kinematics import HOME, PenDownController, fk


class TeleopIK(Node):
    def __init__(self):
        super().__init__('teleop_ik_node')
        P = lambda name, default: self.declare_parameter(name, default).value

        # Order MUST match the joints of the position controller:
        #   ros2 param get /position_controller joints
        self.joints = P('joint_names', ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                                        'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'])
        cmd_topic = P('command_topic', '/position_controller/commands')
        self.tool_length = P('tool_length', 0.0)      # pen tip distance beyond tool0 [m]
        self.heading = P('heading', 0.0)              # rotate W/A/S/D directions about z [rad]
        self.timeout = P('cmd_timeout', 0.3)          # no command for this long -> stop [s]
        self.homing_speed = P('homing_speed', 0.4)    # rad/s on the largest joint move
        rate = P('rate', 100.0)

        # Workspace box around the HOME tip position [m]. Set limit_z_down so the pen
        # can reach the canvas surface but not go through it.
        self.lim = dict(x=P('limit_x', 0.25), y=P('limit_y', 0.25),
                        z_up=P('limit_z_up', 0.10), z_down=P('limit_z_down', 0.20))

        self.gains = dict(kp=P('kp', 5.0), ko=P('ko', 5.0), qdot_max=P('qdot_max', 1.0),
                          accel=P('accel', 0.5), max_pos_err=P('max_pos_err', 0.02))

        self.q_meas = {}
        self.v_cmd = np.zeros(3)
        self.t_cmd = None
        self.state = 'wait'
        self.ctrl = None
        self.t_last = None

        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(Twist, '/teleop/cmd_vel', self.on_cmd, 10)
        self.pub = self.create_publisher(Float64MultiArray, cmd_topic, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info('Waiting for /joint_states ...')

    # ---------------------------------------------------------------- callbacks
    def on_joint_states(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.q_meas[n] = p

    def on_cmd(self, msg):
        c, s = np.cos(self.heading), np.sin(self.heading)
        x, y = msg.linear.x, msg.linear.y
        self.v_cmd = np.array([c * x - s * y, s * x + c * y, msg.linear.z])
        self.t_cmd = self.get_clock().now()       # receive time: no clock sync needed

    # ---------------------------------------------------------------- helpers
    def publish(self, q):
        self.pub.publish(Float64MultiArray(data=[float(v) for v in q]))

    def measured(self):
        if all(j in self.q_meas for j in self.joints):
            return np.array([self.q_meas[j] for j in self.joints])
        return None

    # ---------------------------------------------------------------- main loop
    def tick(self):
        now = self.get_clock().now()
        if self.t_last is None:
            self.t_last = now
            return
        dt = (now - self.t_last).nanoseconds * 1e-9
        self.t_last = now
        if dt <= 0.0:                              # sim paused
            return
        dt = min(dt, 0.1)

        if self.state == 'wait':
            q0 = self.measured()
            if q0 is None:
                return
            self.q_start = q0
            self.t_home = 0.0
            self.T_home = max(3.0, np.max(np.abs(HOME - q0)) / self.homing_speed)
            self.state = 'home'
            self.get_logger().info(f'Moving to HOME in {self.T_home:.1f} s ...')

        elif self.state == 'home':
            self.t_home += dt
            tau = min(1.0, self.t_home / self.T_home)
            s = 3 * tau ** 2 - 2 * tau ** 3        # smoothstep: zero velocity at both ends
            self.publish(self.q_start + s * (HOME - self.q_start))
            if tau >= 1.0:
                self.start_teleop()

        else:  # teleop
            fresh = (self.t_cmd is not None and
                     (now - self.t_cmd).nanoseconds * 1e-9 < self.timeout)   # watchdog
            v = self.v_cmd if fresh else np.zeros(3)
            q, info = self.ctrl.step(v, dt)
            self.publish(q)
            if info['s_min'] < 0.02:
                self.get_logger().warn(f"Near singularity (s_min={info['s_min']:.3f})",
                                       throttle_duration_sec=1.0)
            if info['at_limit']:
                self.get_logger().warn('Joint limit reached', throttle_duration_sec=1.0)

    def start_teleop(self):
        self.ctrl = PenDownController(HOME, tool_length=self.tool_length, **self.gains)
        p = self.ctrl.p_target
        L = self.lim
        self.ctrl.set_bounds(p - [L['x'], L['y'], L['z_down']], p + [L['x'], L['y'], L['z_up']])
        self.state = 'teleop'
        self.get_logger().info(
            f'Teleop active. Pen tip at ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m in the base frame; '
            f'tool z = {fk(HOME, self.tool_length)[:3, 2].round(3)} (want [0 0 -1]).')


def main():
    rclpy.init()
    node = TeleopIK()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()