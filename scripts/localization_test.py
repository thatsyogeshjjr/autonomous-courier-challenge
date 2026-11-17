#!/usr/bin/env python3
"""M3 localization and goal-reaching test against Gazebo ground truth.

Two modes:
  stationary  The robot does not move for --duration simulated seconds. Logs the localization
              estimate (map -> base_link TF) and the true pose at 10 Hz.
  goals       For each goal: requests a plan with ComputePathToPose (records where the
              path ends relative to the goal), then sends NavigateToPose and logs the
              AMCL estimate and the true pose throughout. At each result it records the
              Nav2 status, the true distance to the goal, and the AMCL distance to the goal.

Outputs:
  data/raw/m3/<tag>_trace.csv       t_s, phase, amcl_x, amcl_y, amcl_yaw, true_x, true_y, true_yaw, err_xy_m, err_yaw_rad
  data/raw/m3/<tag>_results.csv     (goals mode) per-goal results
  results/reports/m3_localization_summary.csv   one appended row per test

Usage (nav stack running: scripts/sim_up.sh nav):
  python3 scripts/localization_test.py --mode stationary --duration 60 --tag stationary_r1
  python3 scripts/localization_test.py --mode goals --goals "2,0;0,3;-2,-1" --tag goals_r1
"""

import argparse
import csv
import math
import os
import statistics
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from courier_bringup.eval_utils import GroundTruth, distance, path_length, wrap_angle, yaw_from_quaternion

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
RAW_DIR = os.path.join(REPO, 'data', 'raw', 'm3')
SUMMARY = os.path.join(REPO, 'results', 'reports', 'm3_localization_summary.csv')
STATUS_NAMES = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                GoalStatus.STATUS_CANCELED: 'CANCELED'}


class LocTest(Node):
    def __init__(self, tag):
        super().__init__('localization_test',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.gt = GroundTruth(self)
        # The estimate is the map -> base_link transform: AMCL's map -> odom correction
        # composed with odometry. This is the pose Nav2 itself uses, and unlike /amcl_pose it
        # is available at every instant (AMCL only publishes after a filter update).
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.plan = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        os.makedirs(RAW_DIR, exist_ok=True)
        self.trace_f = open(os.path.join(RAW_DIR, f'{tag}_trace.csv'), 'w', newline='', buffering=1)
        self.trace = csv.writer(self.trace_f)
        self.trace.writerow(['t_s', 'phase', 'amcl_x', 'amcl_y', 'amcl_yaw', 'true_x', 'true_y',
                             'true_yaw', 'err_xy_m', 'err_yaw_rad', 'odom_x', 'odom_y', 'odom_err_xy_m'])
        self.errors = []
        self.phase = 'init'

    @property
    def amcl(self):
        return self._pose_in('map')

    @property
    def odom(self):
        # odom -> base_link from the DiffDrive plugin. The odom origin is the start pose, which is
        # also the map origin, so this is directly comparable with the true pose in the map frame.
        return self._pose_in('odom')

    def _pose_in(self, frame):
        try:
            t = self.tf_buffer.lookup_transform(frame, 'base_link', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds, log=True):
        """Spin for a simulated duration, logging at 10 Hz."""
        end = self.now() + seconds
        next_log = 0.0
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if log and self.now() >= next_log:
                self.log_sample()
                next_log = self.now() + 0.1

    def log_sample(self):
        a, g = self.amcl, self.gt.pose
        if a is None or g is None:
            return
        err = distance(a, g)
        eyaw = wrap_angle(a[2] - g[2])
        self.errors.append(err)
        o = self.odom or (math.nan,) * 3
        self.trace.writerow([f'{self.now():.2f}', self.phase,
                             *(f'{v:.4f}' for v in (*a, *g, err, eyaw, o[0], o[1], distance(o, g)))])

    def wait_ready(self):
        while rclpy.ok() and (self.now() == 0.0 or self.amcl is None or self.gt.pose is None):
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_future(self, fut, timeout_wall):
        start = time.monotonic()
        next_log = 0.0
        while rclpy.ok() and not fut.done() and time.monotonic() - start < timeout_wall:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.now() >= next_log:
                self.log_sample()
                next_log = self.now() + 0.1
        return fut.result() if fut.done() else None

    @staticmethod
    def make_pose(x, y, stamp):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = stamp
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation.w = 1.0
        return ps

    def run_goal(self, gx, gy, timeout_wall):
        row = {'goal_x': gx, 'goal_y': gy}
        stamp = self.get_clock().now().to_msg()
        self.plan.wait_for_server()
        pg = ComputePathToPose.Goal()
        pg.goal = self.make_pose(gx, gy, stamp)
        pg.use_start = False
        h = self.wait_future(self.plan.send_goal_async(pg), 30)
        res = self.wait_future(h.get_result_async(), 30) if h and h.accepted else None
        if res and res.result.path.poses:
            pts = [(p.pose.position.x, p.pose.position.y) for p in res.result.path.poses]
            row.update(plan_ok=1, plan_len_m=path_length(pts), plan_end_to_goal_m=distance(pts[-1], (gx, gy)))
        else:
            row.update(plan_ok=0, plan_len_m=math.nan, plan_end_to_goal_m=math.nan)

        self.phase = f'goal({gx:g},{gy:g})'
        ng = NavigateToPose.Goal()
        ng.pose = self.make_pose(gx, gy, self.get_clock().now().to_msg())
        t0 = self.now()
        self.nav.wait_for_server()
        h = self.wait_future(self.nav.send_goal_async(ng), 30)
        status = 'REJECTED'
        if h and h.accepted:
            r = self.wait_future(h.get_result_async(), timeout_wall)
            if r is None:
                h.cancel_goal_async()
                status = 'TIMEOUT'
            else:
                status = STATUS_NAMES.get(r.status, str(r.status))
        self.spin_for(1.0)  # let the robot stop and AMCL settle before measuring
        a, g = self.amcl, self.gt.pose
        row.update(status=status, nav_time_s=self.now() - t0,
                   true_dist_to_goal_m=distance(g, (gx, gy)), amcl_dist_to_goal_m=distance(a, (gx, gy)),
                   amcl_err_m=distance(a, g), true_x=g[0], true_y=g[1], amcl_x=a[0], amcl_y=a[1])
        self.get_logger().info(f'goal ({gx},{gy}): {status}, true dist {row["true_dist_to_goal_m"]:.2f} m, '
                               f'amcl err {row["amcl_err_m"]:.2f} m, plan end {row["plan_end_to_goal_m"]:.2f} m')
        return row


def append_summary(row):
    os.makedirs(os.path.dirname(SUMMARY), exist_ok=True)
    new = not os.path.exists(SUMMARY)
    with open(SUMMARY, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['stationary', 'goals'], required=True)
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--goals', default='2,0;0,3;-2,-1')
    ap.add_argument('--tag', required=True)
    ap.add_argument('--config', default='baseline', help='label for the configuration under test')
    ap.add_argument('--goal-timeout', type=float, default=180.0, help='wall-clock seconds per goal')
    args = ap.parse_args()

    rclpy.init()
    node = LocTest(args.tag)
    node.wait_ready()
    node.spin_for(2.0)
    summary = {'tag': args.tag, 'config': args.config, 'mode': args.mode}
    if args.mode == 'stationary':
        node.errors.clear()
        node.phase = 'stationary'
        node.spin_for(args.duration)
        e = node.errors
        summary.update(samples=len(e), mean_err_m=statistics.mean(e), max_err_m=max(e),
                       std_err_m=statistics.pstdev(e), goals=0, succeeded=0, max_true_dist_m=math.nan)
    else:
        goals = [tuple(float(v) for v in g.split(',')) for g in args.goals.split(';')]
        rows = [node.run_goal(gx, gy, args.goal_timeout) for gx, gy in goals]
        path = os.path.join(RAW_DIR, f'{args.tag}_results.csv')
        with open(path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            for r in rows:
                w.writerow({k: (f'{v:.4f}' if isinstance(v, float) else v) for k, v in r.items()})
        e = node.errors
        summary.update(samples=len(e), mean_err_m=statistics.mean(e), max_err_m=max(e),
                       std_err_m=statistics.pstdev(e), goals=len(rows),
                       succeeded=sum(r['status'] == 'SUCCEEDED' for r in rows),
                       max_true_dist_m=max(r['true_dist_to_goal_m'] for r in rows))
    append_summary({k: (f'{v:.4f}' if isinstance(v, float) else v) for k, v in summary.items()})
    print(summary)
    node.trace_f.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
