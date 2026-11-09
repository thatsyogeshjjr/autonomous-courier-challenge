#!/usr/bin/env python3
"""M1 kinematic check for the Tugbot in the Gazebo demo world.

Drives three command profiles through /cmd_vel while recording /odom and
/joint_state, then compares the measured motion with what was commanded:

  straight  - constant linear velocity
  rotate    - constant angular velocity in place
  square    - four straight segments and four 90 degree turns, repeated

One run is one call with --profile and --repetition. The caller is
scripts/run_m1_kinematics.sh, which restarts the simulator before every run so
each run starts from the same pose (see worlds/tugbot_warehouse_m1.sdf).
Each run writes a time series CSV under data/raw/m1/ and appends a summary row
to results/reports/m1_kinematics_summary.csv.

Expected values are integrated from the commanded velocities, so a run is
judged on how well the robot executed the command, not on the simulator's
timing. Pass criterion from the experiment brief: a measured displacement or
rotation within 10 % of its expected value.

Run with the simulation and bridge up (the node uses sim time):
  python3 scripts/kinematic_check.py --profile square --repetition 1
"""

import argparse
import csv
import math
import os

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

# Tugbot DiffDrive plugin parameters (fuel movai/models/tugbot/1/model.sdf).
WHEEL_RADIUS = 0.195
WHEEL_SEPARATION = 0.5605

LINEAR_SPEED = 0.3  # m/s
ANGULAR_SPEED = 0.5  # rad/s
SEGMENT_LENGTH = 1.0  # m
STRAIGHT_DURATION = 4.0  # s
ROTATE_DURATION = 4.0  # s
SAMPLE_PERIOD = 0.05  # s (20 Hz)
SETTLE_TIME = 1.0  # s of zero command after each run, to let odometry settle
STEADY_WINDOW = 1.0  # s at the end of a constant-command segment used for steady-state speed

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
RAW_DIR = os.path.join(REPO_DIR, 'data', 'raw', 'm1')
REPORT_DIR = os.path.join(REPO_DIR, 'results', 'reports')
SUMMARY_PATH = os.path.join(REPORT_DIR, 'm1_kinematics_summary.csv')


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def profile(name):
    """Return a list of (duration_s, v_mps, w_radps) segments for a named profile."""
    if name == 'straight':
        return [(STRAIGHT_DURATION, LINEAR_SPEED, 0.0)]
    if name == 'rotate':
        return [(ROTATE_DURATION, 0.0, ANGULAR_SPEED)]
    if name == 'square':
        turn_time = (math.pi / 2.0) / ANGULAR_SPEED
        drive_time = SEGMENT_LENGTH / LINEAR_SPEED
        segments = []
        for _ in range(4):
            segments.append((drive_time, LINEAR_SPEED, 0.0))
            segments.append((turn_time, 0.0, ANGULAR_SPEED))
        return segments
    raise ValueError(name)


class KinematicCheck(Node):
    def __init__(self):
        super().__init__('kinematic_check', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_state', self._on_joints, 10)
        self.odom = None
        self.left_wheel = 0.0
        self.right_wheel = 0.0
        self.joints_received = False

    def _on_odom(self, msg):
        self.odom = msg

    def _on_joints(self, msg):
        names = list(msg.name)
        if 'wheel_left_joint' in names and 'wheel_right_joint' in names:
            self.left_wheel = msg.velocity[names.index('wheel_left_joint')]
            self.right_wheel = msg.velocity[names.index('wheel_right_joint')]
            self.joints_received = True

    def wait_for_data(self):
        while rclpy.ok() and (self.odom is None or not self.joints_received):
            rclpy.spin_once(self, timeout_sec=0.1)

    def spin_for(self, seconds):
        end = self.get_clock().now().nanoseconds * 1e-9 + seconds
        while rclpy.ok() and self.get_clock().now().nanoseconds * 1e-9 < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.cmd_pub.publish(msg)

    def run_profile(self, segments, csv_path):
        """Execute the segments, log samples, and return the integrated expectations."""
        self.wait_for_data()
        rows = []
        start = self.get_clock().now().nanoseconds * 1e-9
        t0 = start
        expected_dist = 0.0
        expected_yaw = 0.0

        command_time = sum(s[0] for s in segments)
        total_time = command_time + SETTLE_TIME
        seg_index = 0
        seg_start = start
        seg_end = start + segments[0][0]
        cmd_v, cmd_w = segments[0][1], segments[0][2]
        next_sample = start

        while rclpy.ok():
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - start >= total_time:
                break

            if now >= seg_end and seg_index + 1 < len(segments):
                seg_index += 1
                seg_start = seg_end
                seg_end += segments[seg_index][0]
                cmd_v, cmd_w = segments[seg_index][1], segments[seg_index][2]
            if now - start >= command_time:
                cmd_v, cmd_w = 0.0, 0.0

            self.publish(cmd_v, cmd_w)
            rclpy.spin_once(self, timeout_sec=0.01)

            if now >= next_sample and self.odom is not None:
                p = self.odom.pose.pose
                rows.append({
                    't_s': round(now - t0, 4),
                    'seg_steady': int(now - seg_start >= STEADY_WINDOW and now - start < command_time),
                    'cmd_v_mps': cmd_v,
                    'cmd_w_radps': cmd_w,
                    'odom_x_m': p.position.x,
                    'odom_y_m': p.position.y,
                    'odom_yaw_rad': yaw_from_quaternion(p.orientation),
                    'wheel_left_radps': self.left_wheel,
                    'wheel_right_radps': self.right_wheel,
                    'wheel_v_mps': 0.5 * WHEEL_RADIUS * (self.left_wheel + self.right_wheel),
                    'wheel_w_radps': (WHEEL_RADIUS / WHEEL_SEPARATION) * (self.right_wheel - self.left_wheel),
                })
                next_sample = now + SAMPLE_PERIOD

        self.publish(0.0, 0.0)

        for seg_duration, v, w in segments:
            expected_dist += abs(v) * seg_duration
            expected_yaw += w * seg_duration

        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        with open(csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

        return rows, expected_dist, expected_yaw


def path_length(rows):
    length = 0.0
    for a, b in zip(rows, rows[1:]):
        length += math.hypot(b['odom_x_m'] - a['odom_x_m'], b['odom_y_m'] - a['odom_y_m'])
    return length


def steady_state_error(rows, key, command_key):
    """Mean wheel-derived speed vs commanded speed, over the steady part of each segment."""
    steady = [r for r in rows if r['seg_steady'] and abs(r[command_key]) > 0.0]
    if not steady:
        return float('nan')
    measured = sum(r[key] for r in steady) / len(steady)
    commanded = sum(r[command_key] for r in steady) / len(steady)
    return 100.0 * abs(measured - commanded) / abs(commanded)


def summarise(name, rep, rows, expected_dist, expected_yaw):
    first, last = rows[0], rows[-1]
    measured_yaw = 0.0
    for a, b in zip(rows, rows[1:]):
        measured_yaw += wrap(b['odom_yaw_rad'] - a['odom_yaw_rad'])
    measured_dist = path_length(rows)
    closure = math.hypot(last['odom_x_m'] - first['odom_x_m'], last['odom_y_m'] - first['odom_y_m'])

    def pct(measured, expected):
        return 100.0 * abs(measured - expected) / abs(expected) if abs(expected) > 1e-9 else float('nan')

    return {
        'profile': name,
        'repetition': rep,
        'expected_path_m': round(expected_dist, 4),
        'odom_path_m': round(measured_dist, 4),
        'path_error_pct': round(pct(measured_dist, expected_dist), 2),
        'expected_yaw_rad': round(expected_yaw, 4),
        'odom_yaw_rad': round(measured_yaw, 4),
        'yaw_error_pct': round(pct(measured_yaw, expected_yaw), 2),
        'closure_m': round(closure, 4),
        'steady_v_error_pct': round(steady_state_error(rows, 'wheel_v_mps', 'cmd_v_mps'), 2),
        'steady_w_error_pct': round(steady_state_error(rows, 'wheel_w_radps', 'cmd_w_radps'), 2),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--profile', required=True, choices=('straight', 'rotate', 'square'))
    parser.add_argument('--repetition', type=int, required=True)
    args = parser.parse_args()

    rclpy.init()
    node = KinematicCheck()
    try:
        csv_path = os.path.join(RAW_DIR, f'{args.profile}_run{args.repetition}.csv')
        rows, dist, yaw = node.run_profile(profile(args.profile), csv_path)
        summary = summarise(args.profile, args.repetition, rows, dist, yaw)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    os.makedirs(REPORT_DIR, exist_ok=True)
    write_header = not os.path.exists(SUMMARY_PATH)
    with open(SUMMARY_PATH, 'a', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(summary.keys()))
        if write_header:
            writer.writeheader()
        writer.writerow(summary)
    print(summary, flush=True)


if __name__ == '__main__':
    main()
