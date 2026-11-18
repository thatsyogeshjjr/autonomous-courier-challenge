#!/usr/bin/env python3
"""M3 obstacle representation check: a placed box must appear in the scans, the costmaps and the plan.

With the nav stack running and the robot at its start pose (map (0, 0), facing +x):
  1. Plan to a goal straight ahead (G) on the empty floor; record the path.
  2. Spawn a 0.5 x 0.5 x 0.6 m box on that path at map (BOX_X, 0).
  3. After the costmaps update, record:
       - front-lidar range at bearing 0 (expected BOX_X - 0.25 - 0.221 m)
       - omni-scan range toward the box
       - local and global costmap value at the face the lidars see (lethal cost 254 is
         published as occupancy value 100; the lidars cannot see the box interior)
  4. Plan to G again and record the smallest distance from the new path to the box centre.
Writes data/raw/m3/obstacle_check.csv (one row per quantity, with the expected value and pass flag).

Usage: python3 scripts/obstacle_check.py   (from the repository root, nav stack running)
"""

import csv
import math
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
BOX_X, BOX_SIZE = 1.6, 0.5
GOAL = (4.0, 0.0)


class Check(Node):
    def __init__(self):
        super().__init__('obstacle_check',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.front = self.omni = self.local = self.glob = None
        self.create_subscription(LaserScan, '/scan/front', lambda m: setattr(self, 'front', m),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan/omni_2d', lambda m: setattr(self, 'omni', m),
                                 qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        # Costmaps publish the full grid once (transient local), then patches on <topic>_updates.
        for name in ('local', 'glob'):
            topic = '/local_costmap/costmap' if name == 'local' else '/global_costmap/costmap'
            self.create_subscription(OccupancyGrid, topic, lambda m, n=name: self._on_grid(n, m), latched)
            self.create_subscription(OccupancyGridUpdate, topic + '_updates',
                                     lambda m, n=name: self._on_update(n, m), 10)
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def _on_grid(self, name, msg):
        msg.data = list(msg.data)
        setattr(self, name, msg)

    def _on_update(self, name, up):
        grid = getattr(self, name)
        if grid is None:
            return
        w = grid.info.width
        for r in range(up.height):
            row = (up.y + r) * w + up.x
            grid.data[row:row + up.width] = up.data[r * up.width:(r + 1) * up.width]

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, fut, timeout=30):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def plan(self):
        self.plan_client.wait_for_server()
        g = ComputePathToPose.Goal()
        g.goal = PoseStamped()
        g.goal.header.frame_id = 'map'
        g.goal.pose.position.x, g.goal.pose.position.y = GOAL
        g.goal.pose.orientation.w = 1.0
        g.use_start = False
        h = self.wait(self.plan_client.send_goal_async(g))
        r = self.wait(h.get_result_async()) if h and h.accepted else None
        return [(p.pose.position.x, p.pose.position.y) for p in r.result.path.poses] if r else []

    @staticmethod
    def scan_at(scan, bearing, origin=(0.0, 0.0)):
        i = int(round((bearing - scan.angle_min) / scan.angle_increment))
        return scan.ranges[i] if 0 <= i < len(scan.ranges) else math.nan

    @staticmethod
    def grid_at(grid, x, y):
        """Grid value at map/odom coordinates (the odom origin coincides with map at the start)."""
        info = grid.info
        c = int((x - info.origin.position.x) / info.resolution)
        r = int((y - info.origin.position.y) / info.resolution)
        if not (0 <= c < info.width and 0 <= r < info.height):
            return None
        return grid.data[r * info.width + c]


def main():
    rclpy.init()
    n = Check()
    n.spin(3.0)
    before = n.plan()
    before_min = min((math.hypot(x - BOX_X, y) for x, y in before), default=math.nan)
    front_before = n.scan_at(n.front, 0.0)
    spawn = subprocess.run([sys.executable, os.path.join(REPO, 'scripts', 'spawn_obstacles.py'),
                            '--box', str(BOX_X), '0.0', str(BOX_SIZE), str(BOX_SIZE), '--name', 'm3_probe'])
    n.spin(8.0)  # several costmap updates (local 5 Hz, global 1 Hz)
    after = n.plan()
    after_min = min((math.hypot(x - BOX_X, y) for x, y in after), default=math.nan)
    face = BOX_X - BOX_SIZE / 2
    omni_bearing = 0.0  # box straight ahead of the omni lidar too (both on the x axis)
    rows = [
        ('spawn_ok', spawn.returncode == 0, 'True', spawn.returncode == 0),
        ('front_range_before_m', front_before, 'longer than the box distance or inf',
         not front_before < face - 0.221 + 0.05),
        ('front_range_after_m', n.scan_at(n.front, 0.0), round(face - 0.221, 3),
         abs(n.scan_at(n.front, 0.0) - (face - 0.221)) < 0.05),
        ('omni_range_after_m', n.scan_at(n.omni, omni_bearing), round(face + 0.1855, 3),
         abs(n.scan_at(n.omni, omni_bearing) - (face + 0.1855)) < 0.05),
        ('local_costmap_value_at_face', n.grid_at(n.local, face + 0.03, 0.0), 100,
         n.grid_at(n.local, face + 0.03, 0.0) == 100),
        ('global_costmap_value_at_face', n.grid_at(n.glob, face + 0.03, 0.0), 100,
         n.grid_at(n.glob, face + 0.03, 0.0) == 100),
        ('path_min_dist_to_box_before_m', round(before_min, 3), '< 0.25 (straight line)', before_min < 0.25),
        ('path_min_dist_to_box_after_m', round(after_min, 3), '>= 0.65 (half box + robot radius 0.4)',
         after_min >= 0.65),
    ]
    out = os.path.join(REPO, 'data', 'raw', 'm3', 'obstacle_check.csv')
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['quantity', 'measured', 'expected', 'pass'])
        for q, v, e, ok in rows:
            w.writerow([q, v, e, int(bool(ok))])
            print(f'{q:32s} {v!s:>10}  expected {e}  {"PASS" if ok else "FAIL"}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
