#!/usr/bin/env python3
"""回环导航失锚恢复仿真探针：重置 Point-LIO → 确认失去可信且停车 → 静止时应自动暖续接，行驶中应保持 LOST
→ 必要时 /initialpose 重锚 → 继续导航。

/initialpose 取后端冻结的最后可信 map→base_footprint（模拟操作员按 RViz 中车辆位置点选），
Gazebo 真值只用于评分，不进入估计。需与 sim_with_nav（localization_mode:=loop）同一 ROS_DOMAIN_ID。
"""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rm27_localization_interfaces.srv import ResetFrontend

from benchmark_rm27_loop_navigation import Monitor, spin_until


def goal_msg(node, x, y):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.header.stamp = node.get_clock().now().to_msg()
    g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y); g.pose.pose.orientation.w = 1.
    return g


def main():
    p = argparse.ArgumentParser(); p.add_argument('--output', type=Path, required=True)
    p.add_argument('--stopped', action='store_true', help='先完成第一段导航、停稳后再重置前端')
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(); node = rclpy.create_node('rm27_loop_reset_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    monitor = Monitor(node); nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    reset = node.create_client(ResetFrontend, '/point_lio/reset')
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    speeds = []
    node.create_subscription(Twist, '/cmd_vel', lambda m: speeds.append((time.monotonic(), math.hypot(m.linear.x, m.linear.y))), 50)
    report = {}
    try:
        assert spin_until(node, lambda: monitor.status and monitor.status.state == 'NORMAL' and monitor.status.global_trusted, 240), 'not anchored'
        assert nav.wait_for_server(timeout_sec=60) and reset.wait_for_service(timeout_sec=30)
        spin_until(node, lambda: False, 3.)
        # 1. 导航中途重置前端。
        future = nav.send_goal_async(goal_msg(node, 5.5, 4.9)); spin_until(node, future.done, 10.)
        handle = future.result()
        if args.stopped:
            first = handle.get_result_async(); spin_until(node, first.done, 120.); spin_until(node, lambda: False, 3.)
        else:
            spin_until(node, lambda: False, 6.)
        report['reset_while'] = 'stopped' if args.stopped else 'moving'
        status = monitor.status
        req = ResetFrontend.Request(); req.instance_id = status.instance_id; req.epoch = status.epoch; req.request_id = int(time.time())
        rf = reset.call_async(req); spin_until(node, rf.done, 10.)
        report['reset'] = dict(accepted=rf.result().accepted, from_epoch=status.epoch, reason=rf.result().reason)
        # 前端重新初始化期间输出过期即失去可信；静止续接可能不经过 LOST 状态。
        lost = spin_until(node, lambda: not monitor.status.global_trusted, 15.)
        state_at_untrusted = monitor.status.state
        t_lost = time.monotonic(); spin_until(node, lambda: False, 3.)
        moving_after = [v for t, v in speeds if t > t_lost + 1. and v > .02]
        report['lost'] = dict(untrusted=lost, state_at_untrusted=state_at_untrusted, state=monitor.status.state,
                              reason=monitor.status.reason,
                              epoch=monitor.status.epoch, cmd_vel_nonzero_after_1s=len(moving_after))
        handle.cancel_goal_async(); spin_until(node, lambda: False, 2.)
        # 2. 先不给人工位姿：静止重置应由后端暖续接自动恢复，行驶中重置应保持 LOST。
        auto = spin_until(node, lambda: monitor.status.state == 'NORMAL' and monitor.status.global_trusted, 25.)
        report['auto_recovery'] = dict(recovered=auto, state=monitor.status.state, reason=monitor.status.reason,
                                       generation=monitor.status.generation)
        if not auto:
            # 操作员按冻结位姿给 /initialpose（不使用真值）。
            tf = monitor.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = tf.transform.translation.x, tf.transform.translation.y
            msg.pose.pose.position.z = tf.transform.translation.z; msg.pose.pose.orientation = tf.transform.rotation
            msg.pose.covariance[0] = msg.pose.covariance[7] = .04; msg.pose.covariance[35] = .03
            truth = monitor.truth.pose.pose.position
            report['initialpose'] = dict(pose=[msg.pose.pose.position.x, msg.pose.pose.position.y],
                                         offset_from_truth_m=math.hypot(msg.pose.pose.position.x - truth.x, msg.pose.pose.position.y - truth.y))
            initial.publish(msg)
        recovered = spin_until(node, lambda: monitor.status.state == 'NORMAL' and monitor.status.global_trusted, 20.)
        truth = monitor.truth.pose.pose.position
        tf = monitor.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        report['recovered'] = dict(ok=recovered, reason=monitor.status.reason, generation=monitor.status.generation,
                                   position_error_m=math.hypot(tf.transform.translation.x - truth.x, tf.transform.translation.y - truth.y))
        # 3. 继续导航并独立评分。
        n0 = len(monitor.samples)
        future = nav.send_goal_async(goal_msg(node, -3.2, 7.52)); spin_until(node, future.done, 10.)
        result = future.result().get_result_async(); spin_until(node, result.done, 120.)
        truth = monitor.truth.pose.pose.position
        after = [s['position_error'] for s in monitor.samples[n0:] if s['trusted']]
        report['continue'] = dict(result='SUCCEEDED' if result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED else 'FAILED',
                                  truth_distance_to_goal=math.hypot(truth.x + 3.2, truth.y - 7.52),
                                  error_mean=sum(after) / max(1, len(after)), error_max=max(after, default=None), samples=len(after))
    finally:
        (args.output / 'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
