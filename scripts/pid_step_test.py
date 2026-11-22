#!/usr/bin/env python3
"""Publish a step reference on /cmd_vel_ref for the wheel_pid node.

The reference is a straight-line speed step: `--speed` for `--step-duration`
seconds, then zero for `--tail-duration` seconds. With `--accel A` (m/s^2) the reference
ramps up and down at A instead of stepping (a reference the actuator can follow). The wheel_pid node turns it into
per-wheel references, corrects them from measured wheel speed, and drives /cmd_vel.
This node never publishes /cmd_vel itself.

Usage (sim and bridge running, wheel_pid running):
  python3 scripts/pid_step_test.py --speed 0.3 --step-duration 6 --tail-duration 2
"""

import argparse

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter


class StepDriver(Node):
    def __init__(self, speed, step_duration, tail_duration, accel=0.0):
        super().__init__('pid_step_driver', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel_ref', 10)
        self.speed = speed
        self.step_duration = step_duration
        self.total = step_duration + tail_duration
        self.accel = accel

    def run(self):
        # Wait for the first sim-clock tick so the step starts at a known sim time.
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.05)
        start = self.get_clock().now().nanoseconds * 1e-9
        while rclpy.ok():
            now = self.get_clock().now().nanoseconds * 1e-9
            elapsed = now - start
            if elapsed >= self.total:
                break
            msg = Twist()
            if self.accel > 0.0:
                up = self.accel * elapsed
                down = self.speed - self.accel * (elapsed - self.step_duration)
                msg.linear.x = max(0.0, min(self.speed, up, down if elapsed >= self.step_duration else self.speed))
            else:
                msg.linear.x = self.speed if elapsed < self.step_duration else 0.0
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.01)
        self.pub.publish(Twist())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--speed', type=float, default=0.3, help='linear speed step (m/s)')
    parser.add_argument('--step-duration', type=float, default=6.0)
    parser.add_argument('--tail-duration', type=float, default=2.0)
    parser.add_argument('--accel', type=float, default=0.0, help='reference ramp (m/s^2); 0 = step')
    args = parser.parse_args()

    rclpy.init()
    node = StepDriver(args.speed, args.step_duration, args.tail_duration, args.accel)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
