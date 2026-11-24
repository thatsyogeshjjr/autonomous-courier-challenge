"""
Inject controlled odometry noise for M5 test D.

The bridge normally publishes the DiffDrive odometry on /odom and the odom -> base_link
transform on /tf. With odom_noise enabled (sensors.launch.py odom_noise:=<level>), the bridge
publishes them on /odom_raw/odom and /odom_raw/tf instead, and this node republishes a
corrupted version on /odom and /tf, so everything downstream (AMCL, Nav2) sees only noisy odometry.

Noise model: each odometry increment between messages, expressed in the robot frame as a
translation d and a rotation dtheta, is perturbed like a wheel-odometry error:
    d'      = d      + N(0, sigma_d^2  * d)
    dtheta' = dtheta + N(0, sigma_r^2  * |dtheta|) + N(0, sigma_rd^2 * d)
The variances are proportional to the increment, so the accumulated error after travelling L
metres has standard deviation sigma_d * sqrt(L) (translation) and sigma_rd * sqrt(L) (heading),
independent of the odometry message rate. The noisy increments are integrated into a separate
pose, so the error drifts as on a real robot instead of being white noise around the truth.

Parameters: sigma_d (m/sqrt(m)), sigma_r (rad/sqrt(rad)), sigma_rd (rad/sqrt(m)), seed.
"""

import math
import random

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

LEVELS = {
    # name: (sigma_d, sigma_r, sigma_rd); drift over the 55 m M4 route in docs/06
    'low': (0.01, 0.02, 0.003),
    'medium': (0.02, 0.05, 0.01),
    'high': (0.05, 0.10, 0.03),
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NoiseModel:
    """Accumulates noisy odometry from true odometry poses (x, y, yaw)."""

    def __init__(self, sigma_d, sigma_r, sigma_rd, seed=0):
        self.s = (sigma_d, sigma_r, sigma_rd)
        self.rng = random.Random(seed)
        self.last = None
        self.pose = None

    def update(self, x, y, yaw):
        if self.last is None:
            self.last = (x, y, yaw)
            self.pose = [x, y, yaw]
            return tuple(self.pose)
        lx, ly, lyaw = self.last
        # Increment in the previous robot frame.
        dxw, dyw = x - lx, y - ly
        c, s = math.cos(lyaw), math.sin(lyaw)
        dx, dy = c * dxw + s * dyw, -s * dxw + c * dyw
        dth = math.atan2(math.sin(yaw - lyaw), math.cos(yaw - lyaw))
        d = math.hypot(dx, dy)
        sd, sr, srd = self.s
        k = 1.0 + self.rng.gauss(0.0, sd) / math.sqrt(d) if d > 1e-6 else 1.0
        dth_n = (dth + self.rng.gauss(0.0, sr) * math.sqrt(abs(dth))
                 + self.rng.gauss(0.0, srd) * math.sqrt(d))
        dx, dy = dx * k, dy * k
        px, py, pyaw = self.pose
        c, s = math.cos(pyaw), math.sin(pyaw)
        self.pose = [px + c * dx - s * dy, py + s * dx + c * dy,
                     math.atan2(math.sin(pyaw + dth_n), math.cos(pyaw + dth_n))]
        self.last = (x, y, yaw)
        return tuple(self.pose)


class OdomNoise(Node):

    def __init__(self):
        super().__init__('odom_noise')
        level = self.declare_parameter('level', 'medium').value
        seed = int(self.declare_parameter('seed', 0).value)
        sd, sr, srd = LEVELS[level]
        sd = self.declare_parameter('sigma_d', sd).value
        sr = self.declare_parameter('sigma_r', sr).value
        srd = self.declare_parameter('sigma_rd', srd).value
        self.model = NoiseModel(sd, sr, srd, seed)
        self.get_logger().info(
            f'odometry noise {level}: sigma_d={sd} sigma_r={sr} sigma_rd={srd} seed={seed}')
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 50)
        self.create_subscription(TFMessage, '/odom_raw/tf', self._on_tf, 100)
        self.create_subscription(Odometry, '/odom_raw/odom', self._on_odom, 50)
        self.noisy = None

    def _on_tf(self, msg):
        out = TFMessage()
        for t in msg.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                tr, q = t.transform.translation, t.transform.rotation
                x, y, yaw = self.model.update(tr.x, tr.y, yaw_of(q))
                self.noisy = (x, y, yaw)
                n = TransformStamped()
                n.header = t.header
                n.child_frame_id = t.child_frame_id
                n.transform.translation.x, n.transform.translation.y = x, y
                n.transform.translation.z = tr.z
                n.transform.rotation.z = math.sin(yaw / 2)
                n.transform.rotation.w = math.cos(yaw / 2)
                out.transforms.append(n)
            else:
                out.transforms.append(t)
        self.tf_pub.publish(out)

    def _on_odom(self, msg):
        if self.noisy is not None:
            x, y, yaw = self.noisy
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.x = msg.pose.pose.orientation.y = 0.0
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.odom_pub.publish(msg)  # twist is passed through unchanged


def main():
    rclpy.init()
    node = OdomNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
