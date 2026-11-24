#!/usr/bin/env python3
"""M5 test C: global planner comparison on the M4 route legs.

With the nav stack running (any planner variant) and the robot at its start pose, requests
ComputePathToPose for every leg of the route (start -> wp1, wp1 -> wp2, ...), using the leg's
start pose explicitly (use_start), REPS times each. Planning on a static map from a fixed
start is deterministic for these planners, so repetitions measure the variation of planning
time (CPU), not of the path.

Records per request: leg, rep, success, path length (m), number of poses, the planner's own
planning time (ms, from the action result) and the wall-clock round trip (ms).
The paths of the first repetition are saved for an offline feasibility check (clearance from
map obstacles, scripts/analyze_m5.py).

Usage: python3 scripts/planner_benchmark.py --label navfn --reps 10
Output: data/raw/m5/C_planner/<label>.csv and <label>_paths.csv
"""

import argparse
import csv
import os
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from courier_bringup.eval_utils import path_length

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
WAYPOINTS = os.path.join(REPO, 'ros2_ws', 'src', 'courier_bringup', 'config', 'waypoints.yaml')


def pose(x, y, stamp):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = stamp
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.w = 1.0
    return p


class Bench(Node):
    def __init__(self):
        super().__init__('planner_benchmark',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def wait(self, fut, timeout=30.0):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        return fut.result() if fut.done() else None

    def plan(self, start, goal):
        g = ComputePathToPose.Goal()
        stamp = self.get_clock().now().to_msg()
        g.start = pose(*start, stamp)
        g.goal = pose(*goal, stamp)
        g.use_start = True
        t0 = time.monotonic()
        h = self.wait(self.client.send_goal_async(g))
        r = self.wait(h.get_result_async()) if h and h.accepted else None
        wall_ms = (time.monotonic() - t0) * 1000
        if r is None or not r.result.path.poses:
            code = getattr(r.result, 'error_code', -1) if r else -1
            return dict(ok=0, length_m='', poses=0, plan_ms='', wall_ms=f'{wall_ms:.1f}',
                        error_code=code), []
        pts = [(p.pose.position.x, p.pose.position.y) for p in r.result.path.poses]
        pt = r.result.planning_time
        return dict(ok=1, length_m=f'{path_length(pts):.3f}', poses=len(pts),
                    plan_ms=f'{(pt.sec + pt.nanosec * 1e-9) * 1000:.2f}', wall_ms=f'{wall_ms:.1f}',
                    error_code=getattr(r.result, 'error_code', 0)), pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--reps', type=int, default=10)
    a = ap.parse_args()
    wps = [(w['x'], w['y']) for w in yaml.safe_load(open(WAYPOINTS))['waypoints']]
    legs = list(zip([(0.0, 0.0)] + wps[:-1], wps))
    rclpy.init()
    n = Bench()
    n.client.wait_for_server()
    out_dir = os.path.join(REPO, 'data', 'raw', 'm5', 'C_planner')
    os.makedirs(out_dir, exist_ok=True)
    fields = ['planner', 'leg', 'start_x', 'start_y', 'goal_x', 'goal_y', 'rep', 'ok', 'length_m', 'poses',
              'plan_ms', 'wall_ms', 'error_code']
    with open(os.path.join(out_dir, f'{a.label}.csv'), 'w', newline='') as f, \
            open(os.path.join(out_dir, f'{a.label}_paths.csv'), 'w', newline='') as fp:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        wp = csv.writer(fp)
        wp.writerow(['leg', 'x', 'y'])
        for i, (s, g) in enumerate(legs):
            for rep in range(1, a.reps + 1):
                row, pts = n.plan(s, g)
                if rep == 1:
                    wp.writerows([i + 1, f'{x:.3f}', f'{y:.3f}'] for x, y in pts)
                row.update(planner=a.label, leg=i + 1, start_x=s[0], start_y=s[1], goal_x=g[0], goal_y=g[1],
                           rep=rep)
                w.writerow(row)
            print(f'{a.label} leg {i + 1}: ok={row["ok"]} length={row["length_m"]} plan_ms={row["plan_ms"]}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
