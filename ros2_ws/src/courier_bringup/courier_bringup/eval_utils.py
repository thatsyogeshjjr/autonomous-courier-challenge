"""
Shared evaluation helpers: geometry, metrics, and ground-truth pose tracking.

Pure functions here have no ROS dependency so they can be unit-tested. The
GroundTruth class subscribes to /ground_truth/pose (bridged from the Gazebo
model pose; see config/bridge.yaml) and converts the world pose to the map frame.

Map frame convention: the saved map's origin is the robot's start pose in
worlds/tugbot_warehouse_m1.sdf, world (3, -3) with yaw 0, so
map = world - (3, -3).
"""

import math

MAP_ORIGIN_IN_WORLD = (3.0, -3.0)


def yaw_from_quaternion(x, y, z, w):
    """Yaw (rad) of a quaternion, assuming roll and pitch are small."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(points):
    """Length (m) of a polyline given as a sequence of (x, y)."""
    return sum(distance(points[i], points[i + 1]) for i in range(len(points) - 1))


class PathAccumulator:
    """Integrates travelled distance, ignoring sub-threshold jitter while stationary."""

    def __init__(self, min_step=0.01):
        self.min_step = min_step
        self.length = 0.0
        self._last = None

    def add(self, x, y):
        if self._last is None:
            self._last = (x, y)
            return
        step = distance(self._last, (x, y))
        if step >= self.min_step:
            self.length += step
            self._last = (x, y)


def world_to_map(x, y):
    return x - MAP_ORIGIN_IN_WORLD[0], y - MAP_ORIGIN_IN_WORLD[1]


def min_valid_range(ranges, range_min, range_max):
    """Smallest finite range inside the sensor limits, or inf if none."""
    best = math.inf
    for r in ranges:
        if range_min <= r <= range_max and r < best:
            best = r
    return best


def efficiency(planned, actual):
    """Path efficiency eta = L_planned / L_actual (challenge section IV-A)."""
    if actual <= 0.0:
        return math.nan
    return planned / actual


class GroundTruth:
    """Latest true robot pose in the map frame, from the Gazebo model pose."""

    def __init__(self, node, topic='/ground_truth/pose'):
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        self.pose = None  # (x, y, yaw) in map frame
        self.stamp = None
        # The topic carries a burst of link poses per update, and only one of them is the model
        # pose; a deep queue is needed so the model pose is not dropped. Best effort is
        # compatible with both reliable and best-effort publishers.
        qos = QoSProfile(depth=200, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(TransformStamped, topic, self._on_pose, qos)

    def _on_pose(self, msg):
        # Link poses (tugbot -> tugbot::<link>) share the topic; keep only the model pose.
        if msg.header.frame_id != 'world_demo':
            return
        t = msg.transform.translation
        q = msg.transform.rotation
        mx, my = world_to_map(t.x, t.y)
        self.pose = (mx, my, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.stamp = msg.header.stamp


# Tugbot body rectangle in base_link (m), from the base mesh bounds; the Nav2 footprint
# adds a 5 cm margin to this (see config/nav2_params.yaml).
BODY_X = (-0.33, 0.27)
BODY_Y = (-0.29, 0.29)
# Planar lidars in base_link: (x, y, yaw), from the Tugbot model SDF.
FRONT_LIDAR = (0.221, 0.0, 0.0)
BACK_LIDAR = (-0.2075, 0.0, math.pi)


def scan_points(ranges, angle_min, angle_increment, range_min, range_max, sensor_pose):
    """Return the valid scan returns as (x, y) points in base_link."""
    sx, sy, syaw = sensor_pose
    pts = []
    for i, r in enumerate(ranges):
        if not (range_min <= r <= range_max):
            continue
        a = syaw + angle_min + i * angle_increment
        pts.append((sx + r * math.cos(a), sy + r * math.sin(a)))
    return pts


def rect_distance(px, py, xr=BODY_X, yr=BODY_Y):
    """Euclidean distance from a point to an axis-aligned rectangle (0 inside)."""
    dx = max(xr[0] - px, 0.0, px - xr[1])
    dy = max(yr[0] - py, 0.0, py - yr[1])
    return math.hypot(dx, dy)


def body_clearance(points):
    """Smallest distance from any obstacle point to the robot body (m); inf if no points."""
    return min((rect_distance(x, y) for x, y in points), default=math.inf)
