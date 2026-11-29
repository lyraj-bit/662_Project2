#!/usr/bin/env python3
"""Keyboard -> /teleop/cmd_vel (geometry_msgs/Twist) at 10 Hz.

  W / S : +x / -x      A / D : +y / -y      R / F : +z / -z (pen up / down)
  X or space : stop    Q : quit

Run in its OWN terminal (needs a real TTY, so not via ros2 launch):
    ros2 run assem teleop_keyboard.py

Backends:
  terminal (default): terminals send no key-up events, so a key counts as "held" for
      `hold_timeout` seconds after its last character. Auto-repeat has an initial delay
      (~0.3-0.5 s), so expect a short stutter right after the first press.
  pynput (-p backend:=pynput): real press/release events and diagonals. Needs
      `pip install pynput` and an X11 session; it listens globally (any window focus).
"""

import os
import select
import sys
import termios
import time
import tty

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

KEYS = {'w': (1, 0, 0), 's': (-1, 0, 0),
        'a': (0, 1, 0), 'd': (0, -1, 0),
        'r': (0, 0, 1), 'f': (0, 0, -1)}

HELP = __doc__.split('Run in')[0]


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.speed = self.declare_parameter('linear_speed', 0.03).value     # m/s
        self.hold_timeout = self.declare_parameter('hold_timeout', 0.15).value
        self.backend = self.declare_parameter('backend', 'terminal').value
        period = 1.0 / self.declare_parameter('publish_rate', 10.0).value

        self.pub = self.create_publisher(Twist, '/teleop/cmd_vel', 10)
        self.last_seen = {}          # terminal backend: key -> last time seen
        self.down = set()            # pynput backend: keys currently pressed
        self.quit = False

        if self.backend == 'pynput':
            from pynput import keyboard

            def key_of(k):
                return getattr(k, 'char', None) and k.char.lower()

            self.listener = keyboard.Listener(
                on_press=lambda k: self.down.add(key_of(k)),
                on_release=lambda k: self.down.discard(key_of(k)))
            self.listener.start()
        else:
            self.fd = sys.stdin.fileno()
            self.old_tty = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)   # raw-ish input, Ctrl-C still works

        print(HELP)
        self.create_timer(period, self.tick)

    def read_terminal(self):
        now = time.monotonic()
        while select.select([sys.stdin], [], [], 0)[0]:
            for ch in os.read(self.fd, 64).decode(errors='ignore').lower():
                if ch == 'q':
                    self.quit = True
                elif ch in ('x', ' '):
                    self.last_seen.clear()
                elif ch in KEYS:
                    self.last_seen[ch] = now
        return {k for k, t in self.last_seen.items() if now - t < self.hold_timeout}

    def tick(self):
        held = self.read_terminal() if self.backend != 'pynput' else set(self.down)
        if self.backend == 'pynput' and ('x' in held or ' ' in held):
            held = set()
        v = np.sum([KEYS[k] for k in held if k in KEYS], axis=0) if held else np.zeros(3)
        n = np.linalg.norm(v)
        if n > 1.0:
            v = v / n                # same speed on diagonals
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = (float(c) for c in v * self.speed)
        self.pub.publish(msg)        # always publish, zeros when nothing is held

    def close(self):
        self.pub.publish(Twist())
        if self.backend == 'pynput':
            self.listener.stop()
        else:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_tty)


def main():
    rclpy.init()
    node = KeyboardTeleop()
    try:
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()