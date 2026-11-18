#!/usr/bin/env python3
"""Spawn box obstacles into the running Gazebo world via the /world/world_demo/create service.

Obstacle sets are defined in ros2_ws/src/courier_bringup/config/obstacles.yaml, in the map
frame (map = world - (3, -3)). Boxes are static, 0.6 m tall, so both planar lidars
(front 0.14 m, omni slice 0.18-0.83 m above the floor) see them.

Usage:
  python3 scripts/spawn_obstacles.py --set blocking_1
  python3 scripts/spawn_obstacles.py --box 2.0 0.5 0.5 0.5 --name probe   # x y sx sy (map frame)
  python3 scripts/spawn_obstacles.py --remove probe
"""

import argparse
import os
import subprocess
import time

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SETS = os.path.join(REPO, 'ros2_ws', 'src', 'courier_bringup', 'config', 'obstacles.yaml')
WORLD = 'world_demo'
MAP_ORIGIN_IN_WORLD = (3.0, -3.0)
HEIGHT = 0.6

BOX_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>{x} {y} {z} 0 0 {yaw}</pose>
    <link name="link">
      <collision name="c"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>{sx} {sy} {h}</size></box></geometry>
        <material><ambient>0.8 0.3 0.1 1</ambient><diffuse>0.8 0.3 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


def gz_service(service, reqtype, reptype, req, timeout_ms=5000):
    cmd = ['gz', 'service', '-s', service, '--reqtype', reqtype, '--reptype', reptype,
           '--timeout', str(timeout_ms), '--req', req]
    out = subprocess.run(cmd, capture_output=True, text=True)
    return out.returncode == 0 and 'data: true' in out.stdout, out.stdout + out.stderr


def wait_for_world(timeout_s=120):
    end = time.time() + timeout_s
    while time.time() < end:
        out = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True).stdout
        if f'/world/{WORLD}/create' in out:
            return True
        time.sleep(1)
    return False


def spawn_box(name, x, y, sx, sy, yaw=0.0):
    wx, wy = x + MAP_ORIGIN_IN_WORLD[0], y + MAP_ORIGIN_IN_WORLD[1]
    sdf = BOX_SDF.format(name=name, x=wx, y=wy, z=HEIGHT / 2, yaw=yaw, sx=sx, sy=sy, h=HEIGHT)
    escaped = sdf.replace('\\', '\\\\').replace('"', '\\"').replace('\n', ' ')
    req = f'sdf: "{escaped}"'
    ok, out = gz_service(f'/world/{WORLD}/create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean', req)
    print(f'spawn {name} at map ({x:.2f}, {y:.2f}) size {sx}x{sy}: {"ok" if ok else "FAILED " + out}')
    return ok


def remove(name):
    req = f'name: "{name}" type: MODEL'
    ok, out = gz_service(f'/world/{WORLD}/remove', 'gz.msgs.Entity', 'gz.msgs.Boolean', req)
    print(f'remove {name}: {"ok" if ok else "FAILED " + out}')
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--set')
    ap.add_argument('--box', nargs=4, type=float, metavar=('X', 'Y', 'SX', 'SY'))
    ap.add_argument('--name', default='obstacle')
    ap.add_argument('--remove')
    a = ap.parse_args()
    if not wait_for_world():
        raise SystemExit('world create service not available')
    ok = True
    if a.remove:
        ok = remove(a.remove)
    if a.box:
        ok = spawn_box(a.name, *a.box) and ok
    if a.set:
        sets = yaml.safe_load(open(SETS))
        for i, b in enumerate(sets[a.set]):
            ok = spawn_box(f'{a.set}_{i}', b['x'], b['y'], b.get('sx', 0.5), b.get('sy', 0.5),
                           b.get('yaw', 0.0)) and ok
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
