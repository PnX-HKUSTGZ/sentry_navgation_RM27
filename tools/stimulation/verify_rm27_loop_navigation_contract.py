#!/usr/bin/env python3
"""回环导航模式（方案 A）ROS 契约：出生锚、行驶中前端重置失锚、人工重锚、静止暖重置续接、配置拒绝与背景缺失。

用合成原子帧和机械 TF 驱动真实 rm27_backend_node，不依赖仿真；需私有 ROS_DOMAIN_ID。
"""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rm27_localization_interfaces.msg import FrontendFrame, LocalizationStatus
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
import tf2_ros

from benchmark_rm27_backend import backend_process, spin, stop

START = [5.0, 2.0, 0.08, 0.0, 0.0, 0.5]       # map←base_footprint 出生位姿 xyz rpy
BASE_IMU = np.array([0.1, 0.0, 0.3])           # base_footprint 下 IMU 杆臂
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def matrix(xyz, rpy=(0, 0, 0)):
    m = np.eye(4); m[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix(); m[:3, 3] = xyz; return m


def stamp(seconds):
    t = Time(); t.sec = int(seconds); t.nanosec = int(round((seconds - int(seconds)) * 1e9)) % 1000000000; return t


def frame(instance, epoch, sequence, t, world_imu):
    m = FrontendFrame(); m.instance_id = instance; m.epoch = epoch; m.sequence = sequence
    o = m.odometry; o.header.stamp = stamp(t); o.header.frame_id = 'camera_init'; o.child_frame_id = 'body'
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, world_imu[:3, 3])
    q = Rotation.from_matrix(world_imu[:3, :3]).as_quat()
    o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = map(float, q)
    for i in range(6): o.pose.covariance[i * 6 + i] = .01
    m.effective_points = 100; m.lidar_updates = 1
    x = world_imu[0, 3]
    pts = np.array([[x + i * .2, j * .2, 1., 1.] for i in range(10) for j in range(10)], dtype='<f4')
    c = PointCloud2(); c.header = copy.deepcopy(o.header); c.width = len(pts); c.height = 1
    c.point_step = 16; c.row_step = 16 * len(pts)
    c.fields = [PointField(name=n, offset=i * 4, datatype=7, count=1) for i, n in enumerate('x y z intensity'.split())]
    c.data = pts.tobytes(); m.cloud = c
    return m


def transform(parent, child, t, mat):
    msg = TransformStamped(); msg.header.frame_id = parent; msg.child_frame_id = child; msg.header.stamp = stamp(t)
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, mat[:3, 3])
    q = Rotation.from_matrix(mat[:3, :3]).as_quat()
    msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = map(float, q)
    return msg


def to_matrix(tf):
    t, r = tf.transform.translation, tf.transform.rotation
    m = np.eye(4); m[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix(); m[:3, 3] = [t.x, t.y, t.z]; return m


def write_bundle(directory):
    """最小地图包：只含背景所需字段，与 loadBundleBackground 契约一致。"""
    xs = np.arange(0, 4, .1)
    pts = np.array([[x, y, 0.] for x in xs for y in xs], dtype='<f4')
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
              f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n')
    source = directory / 'field.pcd'; source.write_bytes(header.encode() + pts.tobytes())
    bundle = directory / 'field.pcd.rm27'; bundle.mkdir()
    (bundle / 'map.pcd').write_bytes(source.read_bytes())
    sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    (bundle / 'manifest.yaml').write_text(json.dumps({
        'format': 'rm27_reference_map_v1', 'frame': 'map', 'map': 'map.pcd', 'map_from_pcd': [0.] * 6,
        'map_sha256': sha(bundle / 'map.pcd'), 'source_pcd_sha256': sha(source), 'views': []}))
    return source


class Harness:
    def __init__(self, node):
        self.node = node; self.status = []
        node.create_subscription(LocalizationStatus, '/rm27_backend/localization_status',
                                 lambda m: self.status.append(m), LATCHED)
        self.background = []
        node.create_subscription(PointCloud2, '/prior_pcd_map', lambda m: self.background.append(m), LATCHED)
        self.frames = node.create_publisher(FrontendFrame, '/point_lio/backend_frame', qos_profile_sensor_data)
        self.initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.static = tf2_ros.StaticTransformBroadcaster(node)
        self.dynamic = tf2_ros.TransformBroadcaster(node)
        self.buffer = tf2_ros.Buffer(); self.listener = tf2_ros.TransformListener(self.buffer, node)
        # 与 loam_interface 一致：odom 为父、camera_init 为子；map→odom 只由后端发布。
        self.static.sendTransform(transform('odom', 'camera_init', time.time(), np.eye(4)))
        self.sequence = {}

    def send(self, instance, epoch, world_imu, t=None):
        t = time.time() if t is None else t
        key = (instance, epoch); self.sequence[key] = self.sequence.get(key, 0) + 1
        world_base = world_imu @ np.linalg.inv(matrix(BASE_IMU))
        self.dynamic.sendTransform(transform('odom', 'base_footprint', t, world_base))
        spin(self.node, .02)
        self.frames.publish(frame(instance, epoch, self.sequence[key], t, world_imu))
        spin(self.node, .08)
        return t

    def drive(self, instance, epoch, start_x, count, step=.05):
        last = None
        for i in range(count):
            last = self.send(instance, epoch, matrix([start_x + i * step, 0., .3])), start_x + i * step
        return last

    def map_base(self, t):
        return to_matrix(self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time.from_msg(stamp(t)),
                                                      timeout=rclpy.duration.Duration(seconds=1.)))

    def latest(self):
        return self.status[-1]


def pose_error(a, b):
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), float(np.degrees(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()))


def run_main(directory, node):
    source = write_bundle(directory)
    overrides = {'constraint.mode': 'loop', 'output.publish_tf': True, 'startup_pose.enabled': True,
                 'startup_pose.map_from_base': START, 'prior_map.file': str(source),
                 'prior_map.transform': [0.] * 6, 'keyframe.min_interval': 0., 'keyframe.max_interval': .1,
                 'state.reset_on_frontend_timeout': False}
    proc = backend_process(directory, overrides)
    h = Harness(node); report = {}
    try:
        spin(node, 2.)
        # 1. 出生锚：车从前端原点附近开出，map 系底盘应等于出生位姿再叠加前端相对运动。
        t, x = h.drive('A', 0, 0., 25)
        spin(node, .3)
        s = h.latest()
        expected = matrix(START[:3], START[3:]) @ matrix([x, 0., 0.])
        e = pose_error(h.map_base(t), expected)
        report['startup'] = dict(state=s.state, trusted=s.global_trusted, map_ready=s.map_ready, reason=s.reason,
                                 position_error_m=e[0], rotation_error_deg=e[1],
                                 background_points=h.background[-1].width if h.background else 0,
                                 background_frame=h.background[-1].header.frame_id if h.background else '')
        assert s.state == 'NORMAL' and s.global_trusted and s.map_ready, report
        assert 'not map-verified' in s.reason, report
        assert e[0] < 1e-3 and e[1] < 1e-3, report
        assert report['startup']['background_points'] == 1600 and report['startup']['background_frame'] == 'map', report
        generation = s.generation

        # 2. 前端重置（epoch 1）：世界系原点改变，必须失锚并撤销导航许可，而不是沿用旧锚。
        t, x = h.drive('A', 1, 0., 10)
        spin(node, .3)
        s = h.latest()
        report['frontend_reset'] = dict(state=s.state, trusted=s.global_trusted, frozen=s.frozen, reason=s.reason)
        assert s.state == 'LOST' and not s.global_trusted and '/initialpose' in s.reason, report

        # 3. 人工 /initialpose：以点击时刻 TF 换算 map←world，新段底盘落在点击位姿。
        click = matrix([-2., 6., 0.], [0, 0, -1.2])
        msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'; msg.header.stamp = stamp(t)
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(click[0, 3]), float(click[1, 3])
        q = Rotation.from_matrix(click[:3, :3]).as_quat()
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = float(q[2]), float(q[3])
        h.initial.publish(msg); spin(node, .3)
        t2, x2 = h.drive('A', 1, x + .05, 15)
        spin(node, .3)
        s = h.latest()
        expected = click @ matrix([x2 - x, 0., 0.])
        e = pose_error(h.map_base(t2), expected)
        report['manual'] = dict(state=s.state, trusted=s.global_trusted, reason=s.reason, generation=s.generation,
                                position_error_m=e[0], rotation_error_deg=e[1])
        assert s.state == 'NORMAL' and s.global_trusted and 'manual' in s.reason, report
        assert s.generation > generation, report
        assert e[0] < 1e-3 and e[1] < 1e-3, report

        # 4. 静止暖重置：停稳后前端重置，新世界系原点/航向改变；无需人工位姿即续接，map 中底盘不动。
        hold = matrix([x2, 0., .3])
        for _ in range(12):
            t3 = h.send('A', 1, hold)
        spin(node, .3)
        before = h.map_base(t3)
        generation = h.latest().generation
        new_world_imu = matrix([0., 0., 0.], [0, 0, .9])   # Point-LIO 新原点 = 当前 IMU，航向任意
        for _ in range(12):
            t4 = h.send('A', 2, new_world_imu)
        spin(node, .3)
        s = h.latest()
        e = pose_error(h.map_base(t4), before)
        report['stationary_reset'] = dict(state=s.state, trusted=s.global_trusted, reason=s.reason,
                                          generation=s.generation, position_error_m=e[0], rotation_error_deg=e[1])
        assert s.state == 'NORMAL' and s.global_trusted and 'stationary frontend reset' in s.reason, report
        assert s.generation > generation, report
        assert e[0] < 1e-3 and e[1] < 1e-3, report
    finally:
        stop(proc)
    report['exit_code'] = proc.returncode
    assert proc.returncode == 0, report
    return report


def run_rejections(directory, node):
    report = {}
    # 4. 回环导航缺出生位姿：节点必须拒绝授予 TF 并退出。
    d = directory / 'no_startup'; d.mkdir()
    proc = backend_process(d, {'constraint.mode': 'loop', 'output.publish_tf': True, 'startup_pose.enabled': False})
    try: proc.wait(timeout=15)
    except Exception: stop(proc)
    log = (d / 'backend.log').read_text()
    report['no_startup'] = dict(exit_code=proc.returncode, message='startup_pose.enabled=true' in log)
    assert proc.returncode not in (0, None) and report['no_startup']['message'], report
    # 5. 地图包缺失：保持不可信并给出修复提示，不能因缺 ROG 背景而放行运动。
    d = directory / 'no_bundle'; d.mkdir()
    source = d / 'field.pcd'; source.write_text('placeholder')
    proc = backend_process(d, {'constraint.mode': 'loop', 'output.publish_tf': True, 'startup_pose.enabled': True,
                               'startup_pose.map_from_base': START, 'prior_map.file': str(source),
                               'keyframe.min_interval': 0., 'keyframe.max_interval': .1})
    h = Harness(node)
    try:
        spin(node, 2.); h.drive('B', 0, 0., 15); spin(node, .3)
        s = h.latest()
        report['no_bundle'] = dict(state=s.state, trusted=s.global_trusted, map_ready=s.map_ready, reason=s.reason)
        assert s.state == 'LOST' and not s.global_trusted and not s.map_ready, report
        assert 'refresh_relocalization_bundle.py' in s.reason, report
    finally:
        stop(proc)
    return report


def main():
    p = argparse.ArgumentParser(); p.add_argument('--output', type=Path, required=True); args = p.parse_args()
    if not os.environ.get('ROS_DOMAIN_ID'): raise RuntimeError('Private ROS_DOMAIN_ID required')
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(); node = rclpy.create_node('loop_navigation_contract')
    try:
        report = run_main(args.output, node)
        report.update(run_rejections(args.output, node))
    finally:
        node.destroy_node(); rclpy.shutdown()
    (args.output / 'result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
