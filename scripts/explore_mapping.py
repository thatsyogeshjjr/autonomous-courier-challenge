#!/usr/bin/env python3
"""Reactive exploration for M3 mapping.

Drives forward until the front lidar sees an obstacle inside a 1.0 m range in a
60 degree cone ahead, then turns in place by a random angle and continues. Runs
for a fixed simulated duration with a fixed random seed so the same exploration
can be repeated. Publishes /cmd_vel only; SLAM Toolbox builds the map.

Usage (simulator, bridge and mapping.launch.py running):
  python3 scripts/explore_mapping.py --duration 240 --seed 1
"""

import argparse
import math
import random

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

DRIVE_SPEED = 0.25  # m/s
TURN_SPEED = 0.5  # rad/s
STOP_RANGE = 1.0  # m
CONE_HALF_ANGLE = math.radians(30.0)


class Explorer(Node):
    def __init__(self, duration, seed):
        super().__init__('mapping_explorer', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan/front', self._on_scan, 10)
        self.duration = duration
        self.rng = random.Random(seed)
        self.front_min = float('inf')

    def _on_scan(self, msg):
        best = float('inf')
        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) <= CONE_HALF_ANGLE and msg.range_min <= r <= msg.range_max:
                best = min(best, r)
        self.front_min = best

    def run(self):
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.05)
        start = self.get_clock().now().nanoseconds * 1e-9
        turn_until = None
        turn_dir = 1.0
        turns = 0
        while rclpy.ok():
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - start >= self.duration:
                break
            msg = Twist()
            if turn_until is not None and now < turn_until:
                msg.angular.z = turn_dir * TURN_SPEED
            elif self.front_min < STOP_RANGE:
                turn_dir = 1.0 if self.rng.random() < 0.5 else -1.0
                angle = self.rng.uniform(1.0, 2.5)
                turn_until = now + angle / TURN_SPEED
                turns += 1
                msg.angular.z = turn_dir * TURN_SPEED
            else:
                turn_until = None
                msg.linear.x = DRIVE_SPEED
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.01)
        self.pub.publish(Twist())
        self.get_logger().info(f'exploration finished after {turns} turns')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duration', type=float, default=240.0, help='simulated seconds')
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()

    rclpy.init()
    node = Explorer(args.duration, args.seed)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
