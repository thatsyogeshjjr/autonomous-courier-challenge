"""
Flatten the Tugbot's 16-layer omni lidar into a 360 degree planar scan.

The front lidar (/scan/front) covers +/-84 degrees with a 5 m range, which left most of the
warehouse unknown during M3 mapping and gave AMCL little to match against. The omni lidar
(16 layers, +/-15 degrees, 100 m) sees the whole room. This node keeps returns in a height
band above the floor, removes returns that fall on the robot body, and publishes the
nearest return per bearing as a LaserScan in the sensor frame.

Input  /scan/omni/points (sensor_msgs/PointCloud2, frame tugbot/scan_omni/scan_omni)
Output /scan/omni_2d     (sensor_msgs/LaserScan, same frame)

ROS parameters
  z_min, z_max   height band relative to the sensor (m); the sensor is 0.532 m above
                 the floor, so the defaults keep 0.18 m to 0.83 m above the floor
  range_max      longest range reported (m)
  bins           angular bins over 360 degrees
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

# Omni lidar position in base_link (Tugbot SDF, link scan_omni).
OMNI_IN_BASE = (-0.1855, 0.0)
# Body rectangle in base_link with a 5 cm margin (see eval_utils.BODY_X/BODY_Y).
BODY_X = (-0.38, 0.32)
BODY_Y = (-0.34, 0.34)


def flatten(xyz, z_min, z_max, range_min, range_max, bins):
    """Return per-bin minimum ranges (inf where no return) for an (N, 3) point array."""
    z = xyz[:, 2]
    keep = np.isfinite(xyz).all(axis=1) & (z >= z_min) & (z <= z_max)
    x, y = xyz[keep, 0], xyz[keep, 1]
    # Drop returns that land on the robot itself.
    bx, by = x + OMNI_IN_BASE[0], y + OMNI_IN_BASE[1]
    on_body = (bx >= BODY_X[0]) & (bx <= BODY_X[1]) & (by >= BODY_Y[0]) & (by <= BODY_Y[1])
    x, y = x[~on_body], y[~on_body]
    r = np.hypot(x, y)
    ok = (r >= range_min) & (r <= range_max)
    r, a = r[ok], np.arctan2(y[ok], x[ok])
    idx = np.clip(((a + math.pi) / (2 * math.pi) * bins).astype(int), 0, bins - 1)
    out = np.full(bins, np.inf, dtype=np.float32)
    np.minimum.at(out, idx, r.astype(np.float32))
    return out


class CloudToScan(Node):

    def __init__(self):
        super().__init__('cloud_to_scan')
        self.z_min = self.declare_parameter('z_min', -0.35).value
        self.z_max = self.declare_parameter('z_max', 0.30).value
        self.range_min = self.declare_parameter('range_min', 0.3).value
        self.range_max = self.declare_parameter('range_max', 20.0).value
        self.bins = int(self.declare_parameter('bins', 720).value)
        self.pub = self.create_publisher(LaserScan, '/scan/omni_2d', qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/scan/omni/points', self._on_cloud,
                                 qos_profile_sensor_data)

    def _on_cloud(self, msg):
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        ranges = flatten(xyz.astype(np.float64), self.z_min, self.z_max,
                         self.range_min, self.range_max, self.bins)
        scan = LaserScan()
        scan.header = msg.header
        scan.angle_increment = 2 * math.pi / self.bins
        scan.angle_min = -math.pi + scan.angle_increment / 2  # bin centres
        scan.angle_max = scan.angle_min + (self.bins - 1) * scan.angle_increment
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
