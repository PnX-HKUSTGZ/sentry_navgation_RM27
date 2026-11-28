#!/usr/bin/env python3
"""回环导航（localization_mode:=loop）仿真全流程评估：按路线发 NavigateToPose，用 Gazebo 真值独立评分。

先用同一 ROS_DOMAIN_ID 启动 sim_with_nav（use_ground_truth_odom:=false localization_mode:=loop）。
真值只用于评分：/ground_truth/odometry 为 Gazebo world←base_footprint，RMUC2027 的 map 系即 world。
"""
import argparse
import collections
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rm27_localization_interfaces.msg import LocalizationStatus
import tf2_ros

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Monitor:
    def __init__(self, node):
        self.node = node
        self.truth = None
        self.status = None
        self.samples = []
        self.transitions = []
        self.diagnostics = {}
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, node)
        node.create_subscription(Odometry, '/ground_truth/odometry', self.on_truth, qos_profile_sensor_data)
        node.create_subscription(LocalizationStatus, '/rm27_backend/localization_status', self.on_status, LATCHED)
        node.create_subscription(DiagnosticArray, '/rm27_backend/diagnostics', self.on_diagnostics, 10)
        self.pending = collections.deque()
        self.last_key = None
        node.create_timer(.2, self.sample, clock=rclpy.clock.Clock())

    def on_status(self, m):
        key = (m.state, m.global_trusted, m.generation, m.segment)
        if not self.transitions or self.transitions[-1]['key'] != list(key):
            self.transitions.append(dict(key=list(key), state=m.state, trusted=m.global_trusted,
                                         generation=m.generation, segment=m.segment, reason=m.reason,
                                         wall=time.time()))
        self.status = m

    def on_diagnostics(self, m):
        for s in m.status:
            if s.name == 'rm27_backend':
                self.diagnostics = {v.key: v.value for v in s.values}

    def on_truth(self, m):
        self.truth = m
        self.pending.append(m)
        while len(self.pending) > 400:
            self.pending.popleft()

    def sample(self):
        """map→odom 按前端帧时间发布、比真值晚约一帧；取 TF 已覆盖的最近一条真值评估。"""
        m = next((c for c in reversed(self.pending) if self.tf.can_transform(
            'map', 'base_footprint', rclpy.time.Time.from_msg(c.header.stamp))), None)
        if m is None:
            return
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        if key == self.last_key:
            return
        self.last_key = key
        tf = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time.from_msg(m.header.stamp))
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t, r = tf.transform.translation, tf.transform.rotation
        self.samples.append(dict(
            t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            truth=[p.x, p.y, yaw(q)], estimate=[t.x, t.y, yaw(r)],
            position_error=math.hypot(t.x - p.x, t.y - p.y), yaw_error_deg=abs(math.degrees(wrap(yaw(r) - yaw(q)))),
            trusted=bool(self.status and self.status.global_trusted),
            state=self.status.state if self.status else ''))


def spin_until(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if predicate():
            return True
    return False


def stats(values):
    if not values:
        return None
    a = np.asarray(values)
    return dict(mean=float(a.mean()), p95=float(np.percentile(a, 95)), max=float(a.max()), n=int(len(a)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--routes', type=Path, default=Path(__file__).with_name('loop_navigation_routes.json'))
    p.add_argument('--ready-timeout', type=float, default=240.)
    p.add_argument('--goal-tolerance', type=float, default=.5)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('rm27_loop_navigation_benchmark',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    monitor = Monitor(node)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    report = dict(routes=str(args.routes), goals=[])
    try:
        ready = spin_until(node, lambda: monitor.status is not None and monitor.status.state == 'NORMAL'
                           and monitor.status.global_trusted and monitor.truth is not None, args.ready_timeout)
        report['ready'] = ready
        report['ready_reason'] = monitor.status.reason if monitor.status else 'no status'
        if not ready or not client.wait_for_server(timeout_sec=60.):
            raise RuntimeError(f'not ready: {report["ready_reason"]}')
        spin_until(node, lambda: False, 5.)  # 让规划/控制链稳定
        for route in json.loads(args.routes.read_text()):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(route['x']), float(route['y'])
            goal.pose.pose.orientation.w = 1.
            start = time.monotonic()
            future = client.send_goal_async(goal)
            spin_until(node, future.done, 10.)
            handle = future.result() if future.done() else None
            record = dict(name=route['name'], goal=[route['x'], route['y']])
            if handle is None or not handle.accepted:
                record.update(result='REJECTED')
            else:
                result = handle.get_result_async()
                finished = spin_until(node, result.done, float(route.get('timeout', 90)))
                if not finished:
                    handle.cancel_goal_async(); spin_until(node, lambda: False, 2.)
                    record.update(result='TIMEOUT')
                else:
                    status = result.result().status
                    record.update(result={GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                                          GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(status, str(status)))
            truth = monitor.truth.pose.pose.position
            record.update(wall_s=round(time.monotonic() - start, 1),
                          truth_distance_to_goal=math.hypot(truth.x - route['x'], truth.y - route['y']),
                          loop_accepted=int(monitor.diagnostics.get('loop_accepted', 0)),
                          generation=monitor.status.generation if monitor.status else None)
            record['reached'] = record['result'] == 'SUCCEEDED' and record['truth_distance_to_goal'] <= args.goal_tolerance
            report['goals'].append(record)
            print(json.dumps(record), flush=True)
            (args.output / 'report.json').write_text(json.dumps(report, indent=2))
    finally:
        trusted = [s for s in monitor.samples if s['trusted']]
        report['samples'] = len(monitor.samples)
        report['trusted_fraction'] = len(trusted) / max(1, len(monitor.samples))
        report['position_error_m'] = stats([s['position_error'] for s in trusted])
        report['yaw_error_deg'] = stats([s['yaw_error_deg'] for s in trusted])
        report['goals_reached'] = sum(g.get('reached', False) for g in report['goals'])
        report['goals_total'] = len(report['goals'])
        report['states_seen'] = sorted({t['state'] for t in monitor.transitions})
        report['transitions'] = monitor.transitions
        report['final_diagnostics'] = {k: v for k, v in monitor.diagnostics.items()
                                       if k.startswith(('loop_', 'segment', 'graph_failures', 'global_anchor',
                                                        'keyframes_total', 'active_states', 'process_ms_max'))}
        (args.output / 'samples.json').write_text(json.dumps(monitor.samples))
        (args.output / 'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps({k: report[k] for k in ('goals_reached', 'goals_total', 'trusted_fraction',
                                                 'position_error_m', 'yaw_error_deg', 'states_seen')}, indent=2))
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
