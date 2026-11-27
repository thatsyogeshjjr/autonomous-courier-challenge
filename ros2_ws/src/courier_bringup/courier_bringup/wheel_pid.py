"""
Wheel-speed PID loop around the Tugbot's DiffDrive plugin.

    /cmd_vel_ref  --inverse kinematics-->  per-wheel reference omega (rad/s)
    /joint_state  --wheel velocity------>  measured per-wheel omega (rad/s)
    PID per wheel  -->  corrected omega  --forward kinematics-->  /cmd_vel

The DiffDrive plugin turns /cmd_vel into wheel joint velocities. This node sits
in front of it and corrects the command from measured wheel speed. Gains,
output limits and the log path are ROS parameters.
"""

import csv

from courier_bringup.pid import PID
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

WHEEL_RADIUS = 0.195
WHEEL_SEPARATION = 0.5605


class WheelPid(Node):

    def __init__(self):
        super().__init__('wheel_pid')
        self.declare_parameter('kp', 1.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.0)
        self.declare_parameter('output_limit', 3.0)  # rad/s correction bound per wheel
        self.declare_parameter('log_path', '')
        self.declare_parameter('anti_windup', True)

        kp = self.get_parameter('kp').value
        ki = self.get_parameter('ki').value
        kd = self.get_parameter('kd').value
        limit = self.get_parameter('output_limit').value
        aw = self.get_parameter('anti_windup').value
        self.left = PID(kp, ki, kd, -limit, limit, anti_windup=aw)
        self.right = PID(kp, ki, kd, -limit, limit, anti_windup=aw)

        self.ref_left = 0.0
        self.ref_right = 0.0
        self.meas_left = 0.0
        self.meas_right = 0.0
        self.joints_seen = False
        self.last_stamp = None

        self.log_file = None
        self.log_writer = None
        log_path = self.get_parameter('log_path').value
        if log_path:
            # Line-buffered, so the log survives SIGTERM.
            self.log_file = open(log_path, 'w', newline='', buffering=1)
            self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow([
                't_s', 'ref_left_radps', 'ref_right_radps', 'meas_left_radps',
                'meas_right_radps', 'out_left_radps', 'out_right_radps',
            ])

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel_ref', self._on_ref, 10)
        self.create_subscription(JointState, '/joint_state', self._on_joints, 10)

    def _on_ref(self, msg):
        v = msg.linear.x
        w = msg.angular.z
        self.ref_left = (v - 0.5 * WHEEL_SEPARATION * w) / WHEEL_RADIUS
        self.ref_right = (v + 0.5 * WHEEL_SEPARATION * w) / WHEEL_RADIUS

    def _on_joints(self, msg):
        names = list(msg.name)
        if 'wheel_left_joint' not in names or 'wheel_right_joint' not in names:
            return
        self.meas_left = msg.velocity[names.index('wheel_left_joint')]
        self.meas_right = msg.velocity[names.index('wheel_right_joint')]
        self.joints_seen = True

        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_stamp is None:
            self.last_stamp = now
            return
        dt = now - self.last_stamp
        self.last_stamp = now
        if dt <= 0.0:
            return

        # Wheel references are the commanded speeds; the PID corrects them using measured speed.
        out_left = self.ref_left + self.left.update(self.ref_left, self.meas_left, dt)
        out_right = self.ref_right + self.right.update(self.ref_right, self.meas_right, dt)

        cmd = Twist()
        cmd.linear.x = 0.5 * WHEEL_RADIUS * (out_left + out_right)
        cmd.angular.z = (WHEEL_RADIUS / WHEEL_SEPARATION) * (out_right - out_left)
        self.cmd_pub.publish(cmd)

        if self.log_writer is not None:
            self.log_writer.writerow([
                f'{now:.4f}', f'{self.ref_left:.5f}', f'{self.ref_right:.5f}',
                f'{self.meas_left:.5f}', f'{self.meas_right:.5f}',
                f'{out_left:.5f}', f'{out_right:.5f}',
            ])

    def destroy_node(self):
        if self.log_file is not None:
            self.log_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WheelPid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
