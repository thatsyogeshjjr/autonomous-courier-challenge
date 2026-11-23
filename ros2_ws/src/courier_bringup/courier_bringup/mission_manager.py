"""
M4 waypoint mission manager.

Sends a fixed sequence of NavigateToPose goals to Nav2 (bt_navigator), tracks acceptance,
completion, failure and recovery with the state machine in mission_logic.py, and records
one row per trial with the metrics required by the challenge (section IV-A).

Data flow: mission_manager -> NavigateToPose action -> bt_navigator -> planner_server
(global path) -> controller_server (cmd_vel_smoothed) -> collision_monitor -> /cmd_vel ->
Gazebo DiffDrive. Feedback: /odom + /tf, /scan/front, AMCL (map -> odom).

Mission-level recovery: when a goal ends without success it is re-sent once after both
costmaps are cleared. Two consecutive failed waypoints, or the mission time limit, trigger a
safe stop: the active goal is cancelled and zero velocity is commanded.

Success (defined before testing): every waypoint SUCCEEDED, the true robot position was within
success_tolerance of each goal when Nav2 reported success, no collision, and the mission
finished within mission_timeout.

Evaluation inputs (never used for control): /ground_truth/pose for actual path length,
final pose error and goal distance; /scan/front and /scan/back for body clearance.

Outputs in log_dir:
  trials.csv              one row per trial (appended)
  <trial_id>_events.csv   state-machine events
  <trial_id>_trace.csv    5 Hz trace of true and estimated pose and clearance
  <trial_id>_plans.csv    first global plan of every goal attempt (for path-tracking error)
"""

import csv
import fcntl
import math
import os

from action_msgs.msg import GoalStatus
from courier_bringup.eval_utils import (
    BACK_LIDAR, body_clearance, distance, efficiency, FRONT_LIDAR, GroundTruth, path_length,
    PathAccumulator, scan_points, yaw_from_quaternion)
from courier_bringup.mission_logic import ACTIVE, Mission, RETRYING, SENDING
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
import yaml

TRIAL_FIELDS = [
    'trial_id', 'config_id', 'controller_gains', 'planner', 'speed_limit_mps', 'noise',
    'obstacles', 'success', 'termination', 'goals_total', 'goals_reached', 'mission_time_s',
    'planned_len_m', 'actual_len_m', 'path_efficiency', 'min_clearance_m', 'collision',
    'nav2_recoveries', 'mission_retries', 'recovery_events', 'final_goal_err_m',
    'final_loc_err_m', 'max_goal_err_m', 'goal_outcomes']

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def load_waypoints(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    return [(float(w['x']), float(w['y']), float(w.get('yaw', 0.0))) for w in data['waypoints']]


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')
        p = self.declare_parameter
        p('waypoints_file', '')
        p('trial_id', 'trial')
        p('config_id', 'baseline')
        p('log_dir', os.path.join(os.getcwd(), 'data', 'raw', 'm4'))
        p('goal_timeout_s', 120.0)       # simulated seconds per attempt
        p('mission_timeout_s', 900.0)    # simulated seconds for the whole mission
        p('success_tolerance_m', 0.5)
        p('collision_clearance_m', 0.02)
        p('start_delay_s', 2.0)
        # Metadata copied into the trial row so every trial carries its configuration.
        p('controller_gains', 'n/a')
        p('planner', 'NavFn')
        p('speed_limit_mps', 0.3)
        p('noise', 'none')
        p('obstacles', 'none')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = {n: g(n) for n in (
            'trial_id', 'config_id', 'log_dir', 'goal_timeout_s', 'mission_timeout_s',
            'success_tolerance_m', 'collision_clearance_m', 'start_delay_s', 'controller_gains',
            'planner', 'speed_limit_mps', 'noise', 'obstacles')}
        wp_file = g('waypoints_file')
        if not wp_file:
            raise RuntimeError('parameter waypoints_file is required')
        self.mission = Mission(load_waypoints(wp_file))
        self.goal_err = {}  # goal index -> true distance to goal at success

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.clear_clients = [
            self.create_client(ClearEntireCostmap,
                               '/global_costmap/clear_entirely_global_costmap'),
            self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')]
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gt = GroundTruth(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.create_subscription(LaserScan, '/scan/front', lambda m: self._on_scan(m, FRONT_LIDAR),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan/back', lambda m: self._on_scan(m, BACK_LIDAR),
                                 qos_profile_sensor_data)

        self.planned = {}  # (goal index, attempt) -> length of the first plan for that attempt
        self.plan_points = {}  # (goal index, attempt) -> [(x, y), ...] of that plan
        self.path_acc = PathAccumulator()
        self.min_clearance = math.inf
        self.collisions = 0
        self._in_collision = False
        self.goal_handle = None
        self.pending = None   # future in flight
        self.attempt_t0 = None
        self.t0 = None
        self.t_ready = None
        self.result_written = False

        os.makedirs(self.cfg['log_dir'], exist_ok=True)
        base = os.path.join(self.cfg['log_dir'], self.cfg['trial_id'])
        self.trace_f = open(base + '_trace.csv', 'w', newline='', buffering=1)
        self.trace = csv.writer(self.trace_f)
        self.trace.writerow(['t_s', 'state', 'goal', 'true_x', 'true_y', 'true_yaw',
                             'est_x', 'est_y', 'est_yaw', 'clearance_m'])
        self.events_path = base + '_events.csv'
        self._clear_by_sensor = {}
        self.create_timer(0.1, self._tick)
        # Wall-clock watchdog: the main tick runs on simulated time, so if the simulator stalls
        # nothing would be logged at all. Report which start condition is missing.
        self._wall_start = self.get_clock().now()
        self.create_timer(30.0, self._watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.2, self._log_trace)

    # -- inputs -----------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_plan(self, msg):
        m = self.mission
        if m.state != ACTIVE or not msg.poses:
            return
        key = (m.current, m.goal.attempts)
        if key not in self.planned:
            pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
            self.planned[key] = path_length(pts)
            self.plan_points[key] = pts

    def _on_scan(self, msg, sensor):
        pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                          max(msg.range_min, 0.05), msg.range_max, sensor)
        c = body_clearance(pts)
        self._clear_by_sensor[sensor] = c
        if self.t0 is None or self.mission.finished:
            return
        self.min_clearance = min(self.min_clearance, c)
        hit = c < self.cfg['collision_clearance_m']
        if hit and not self._in_collision:
            self.collisions += 1
            self.mission._event(self.now(), 'collision', f'clearance {c:.3f} m')
            self.get_logger().warn(f'collision: body clearance {c:.3f} m')
        self._in_collision = hit

    def estimate(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def _log_trace(self):
        if self.t0 is None or self.result_written or self.gt.pose is None:
            return
        self.path_acc.add(self.gt.pose[0], self.gt.pose[1])
        est = self.estimate() or (math.nan,) * 3
        clearance = min(self._clear_by_sensor.values(), default=math.inf)
        self.trace.writerow([f'{self.now() - self.t0:.2f}', self.mission.state,
                             self.mission.current, *(f'{v:.4f}' for v in (*self.gt.pose, *est)),
                             f'{clearance:.3f}'])

    # -- main loop ----------------------------------------------------------------
    def _tick(self):
        m = self.mission
        now = self.now()
        if self.result_written:
            return
        if m.finished:
            self._finish()
            return
        if self.t0 is None:
            ready = (now > 0.0 and self.gt.pose is not None and self.estimate() is not None
                     and self.nav.server_is_ready())
            if not ready:
                return
            if self.t_ready is None:
                self.t_ready = now
            if now - self.t_ready < self.cfg['start_delay_s']:
                return
            self.t0 = now
            self.path_acc.add(self.gt.pose[0], self.gt.pose[1])
            m.start(now)
            self._send_goal()
            return
        if now - self.t0 > self.cfg['mission_timeout_s']:
            self._cancel()
            m.abort(now, 'mission time limit')
            return
        if m.state in (SENDING, ACTIVE) and self.attempt_t0 is not None \
                and now - self.attempt_t0 > self.cfg['goal_timeout_s']:
            self._cancel()
            self.goal_handle = None
            self.pending = None
            self._on_outcome('TIMEOUT', f'no result after {self.cfg["goal_timeout_s"]:.0f} s')

    def _watchdog(self):
        if self.t0 is not None or self.result_written:
            return
        self.get_logger().warn(
            'waiting to start: sim time %.1f s, ground truth %s, map->base_link %s, '
            'navigate_to_pose server %s'
            % (self.now(), 'ok' if self.gt.pose is not None else 'MISSING',
               'ok' if self.estimate() is not None else 'MISSING',
               'ready' if self.nav.server_is_ready() else 'NOT READY'))
        if self.now() == 0.0:
            # Seen in 6 of 77 parallel trials: every other node ran on sim time, but this node's
            # /clock subscription never delivered a message. Toggling use_sim_time makes rclpy
            # destroy and recreate that subscription.
            self.get_logger().warn('no /clock received: recreating the clock subscription')
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    def _send_goal(self):
        g = self.mission.goal
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = g.x, g.y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(g.yaw / 2), math.cos(g.yaw / 2)
        goal = NavigateToPose.Goal()
        goal.pose = ps
        self.attempt_t0 = self.now()
        self.get_logger().info(f'goal {g.index}: ({g.x:.2f}, {g.y:.2f}) attempt {g.attempts}')
        fut = self.nav.send_goal_async(goal, feedback_callback=self._on_feedback)
        self.pending = fut
        fut.add_done_callback(lambda f: self._on_goal_response(f, fut))

    def _on_goal_response(self, fut, token):
        if token is not self.pending:
            return  # stale (timed out already)
        handle = fut.result()
        if not handle.accepted:
            self._on_outcome('REJECTED')
            return
        self.goal_handle = handle
        self.mission.on_accepted(self.now())
        rfut = handle.get_result_async()
        self.pending = rfut
        rfut.add_done_callback(lambda f: self._on_result(f, rfut))

    def _on_feedback(self, fb):
        self.mission.on_feedback(fb.feedback.number_of_recoveries)

    def _on_result(self, fut, token):
        if token is not self.pending:
            return
        self.goal_handle = None
        self.pending = None
        self._on_outcome(STATUS.get(fut.result().status, str(fut.result().status)))

    def _on_outcome(self, outcome, detail=''):
        m = self.mission
        idx = m.current
        if outcome == 'SUCCEEDED' and self.gt.pose is not None:
            g = m.goal
            err = distance(self.gt.pose, (g.x, g.y))
            self.goal_err[idx] = err
            detail = f'true distance to goal {err:.3f} m'
        m.on_result(self.now(), outcome, detail)
        self.get_logger().info(f'goal {idx}: {outcome} {detail} -> {m.state}')
        if m.state == RETRYING:
            self._clear_costmaps()
            m.retry(self.now())
            self._send_goal()
        elif m.state == SENDING:
            self._send_goal()

    def _clear_costmaps(self):
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    def _cancel(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def _safe_stop(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())

    # -- results --------------------------------------------------------------
    def _finish(self):
        self._safe_stop()
        m, c = self.mission, self.cfg
        now = self.now()
        final_goal = m.goals[-1]
        pose = self.gt.pose
        est = self.estimate()
        planned = sum(self.planned.get((g.index, g.attempts), 0.0) for g in m.goals
                      if g.outcome == 'SUCCEEDED')
        actual = self.path_acc.length
        all_ok = m.goals_reached == len(m.goals)
        within_tol = all(self.goal_err.get(i, math.inf) <= c['success_tolerance_m']
                         for i in range(len(m.goals)))
        mission_time = now - self.t0
        success = (all_ok and within_tol and self.collisions == 0
                   and mission_time <= c['mission_timeout_s'])
        if all_ok:
            termination = m.state
        else:
            termination = m.events[-1][4] if m.state == 'SAFE_STOP' else 'goals failed'
        row = {
            'trial_id': c['trial_id'], 'config_id': c['config_id'],
            'controller_gains': c['controller_gains'], 'planner': c['planner'],
            'speed_limit_mps': c['speed_limit_mps'], 'noise': c['noise'],
            'obstacles': c['obstacles'],
            'success': int(success), 'termination': termination,
            'goals_total': len(m.goals), 'goals_reached': m.goals_reached,
            'mission_time_s': f'{mission_time:.2f}',
            'planned_len_m': f'{planned:.3f}', 'actual_len_m': f'{actual:.3f}',
            'path_efficiency': f'{efficiency(planned, actual):.3f}' if all_ok else 'nan',
            'min_clearance_m': f'{self.min_clearance:.3f}', 'collision': int(self.collisions > 0),
            'nav2_recoveries': m.nav2_recoveries, 'mission_retries': m.mission_retries,
            'recovery_events': m.nav2_recoveries + m.mission_retries,
            'final_goal_err_m': f'{distance(pose, (final_goal.x, final_goal.y)):.3f}',
            'final_loc_err_m': f'{distance(pose, est):.3f}' if est else 'nan',
            'max_goal_err_m': f'{max(self.goal_err.values()):.3f}' if self.goal_err else 'nan',
            'goal_outcomes': ' '.join(g.outcome or 'NONE' for g in m.goals),
        }
        path = os.path.join(c['log_dir'], 'trials.csv')
        with open(path, 'a', newline='') as f:
            # Parallel experiment workers append to the same file; lock it for the write.
            fcntl.flock(f, fcntl.LOCK_EX)
            w = csv.DictWriter(f, fieldnames=TRIAL_FIELDS)
            if f.tell() == 0:
                w.writeheader()
            w.writerow(row)
        with open(os.path.join(c['log_dir'], f'{c["trial_id"]}_plans.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['goal', 'attempt', 'x', 'y'])
            for (gi, att), pts in sorted(self.plan_points.items()):
                for x, y in pts:
                    w.writerow([gi, att, f'{x:.3f}', f'{y:.3f}'])
        with open(self.events_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'state', 'goal', 'event', 'detail'])
            for t, state, goal, event, detail in m.events:
                w.writerow([f'{t - self.t0:.2f}', state, goal, event, detail])
        self.trace_f.close()
        self.result_written = True
        self.get_logger().info(
            f'trial {c["trial_id"]} finished: success={int(success)} '
            f'reached={m.goals_reached}/{len(m.goals)} time={mission_time:.1f}s')


def main():
    rclpy.init()
    node = MissionManager()
    try:
        while rclpy.ok() and not node.result_written:
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(10):  # flush the safe-stop commands
            node._safe_stop()
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
