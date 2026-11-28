#!/usr/bin/env python3
"""Verify delayed, missing and recovered source-time TF without a simulator.

Requires a private ROS_DOMAIN_ID; publishes only synthetic frames, TF and /clock.
The tiny synthetic map is a loop-mode background, not localization evidence.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.qos import qos_profile_sensor_data
from rm27_localization_interfaces.msg import FrontendFrame, LocalizationStatus
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from benchmark_rm27_backend import backend_process, spin, startup, stop
from verify_rm27_backend_contract import frame


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def background(directory):
    path = directory / "map.pcd"
    points = "".join(f"{i * 0.2} {j * 0.2} 1\n" for i in range(10) for j in range(10))
    path.write_text(
        "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        "WIDTH 100\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 100\nDATA ascii\n"
        + points
    )
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    (directory / "manifest.yaml").write_text(
        yaml.safe_dump(
            {
                "format": "rm27_reference_map_v1",
                "frame": "map",
                "map": "map.pcd",
                "map_sha256": digest,
                "source_pcd_sha256": digest,
                "map_from_pcd": [0.0] * 6,
            }
        )
    )
    return path, digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not os.environ.get("ROS_DOMAIN_ID"):
        raise RuntimeError("Private ROS_DOMAIN_ID required")
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    map_path, digest = background(args.output)
    os.environ["ROS_LOG_DIR"] = str(args.output / "ros")
    report = {
        "commit": subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True
        ).strip(),
        "domain": os.environ["ROS_DOMAIN_ID"],
        "map_sha256": digest,
        "localization": "loop with synthetic startup pose",
        "normal_samples": 30,
    }
    rclpy.init()
    node = rclpy.create_node("backend_tf_contract_test")
    outputs, statuses, diagnostics, warnings, transforms = [], [], [], [], []
    node.create_subscription(Odometry, "/rm27_backend/odometry", outputs.append, 100)
    node.create_subscription(
        LocalizationStatus, "/rm27_backend/localization_status", statuses.append, 100
    )
    node.create_subscription(
        DiagnosticArray, "/rm27_backend/diagnostics", diagnostics.append, 10
    )
    node.create_subscription(
        TFMessage,
        "/tf",
        lambda m: transforms.extend(
            t
            for t in m.transforms
            if t.header.frame_id == "map" and t.child_frame_id == "odom"
        ),
        100,
    )
    node.create_subscription(
        Log,
        "/rosout",
        lambda m: (
            warnings.append(m.msg)
            if m.name == "rm27_backend" and m.level >= Log.WARN
            else None
        ),
        100,
    )
    frames = node.create_publisher(
        FrontendFrame, "/point_lio/backend_frame", qos_profile_sensor_data
    )
    clock = node.create_publisher(Clock, "/clock", 10)
    static_tf = StaticTransformBroadcaster(node)
    dynamic_tf = TransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = "odom"
    transform.child_frame_id = "camera_init"
    transform.transform.rotation.w = 1.0
    static_tf.sendTransform(transform)
    proc = backend_process(
        args.output,
        {
            "use_sim_time": True,
            "constraint.mode": "loop",
            "output.publish_tf": True,
            "startup_pose.enabled": True,
            "prior_map.file": str(map_path),
            "recovery.map_bundle": str(args.output),
            "state.reset_on_frontend_timeout": False,
        },
    )
    started = time.monotonic()

    def until(predicate, timeout=2.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            assert proc.poll() is None, "backend exited; inspect backend.log"
            rclpy.spin_once(node, timeout_sec=0.01)
        assert predicate(), "condition timed out; inspect backend.log"

    def set_time(sequence):
        stamp = startup.stamp(10.0 + sequence * 0.1)
        clock.publish(Clock(clock=stamp))
        spin(node, 0.025)
        return stamp

    def send_tf(stamp):
        transform.header.stamp = stamp
        transform.child_frame_id = "base_footprint"
        dynamic_tf.sendTransform(transform)

    def send_frame(sequence):
        frames.publish(frame("tf-contract", 0, sequence, 10.0 + sequence * 0.1, 0.0))

    try:
        until(lambda: frames.get_subscription_count() > 0, 10.0)
        spin(node, 0.3)
        stamp = set_time(1)
        send_tf(stamp)
        spin(node, 0.1)
        send_frame(1)
        until(lambda: outputs and ns(outputs[-1].header.stamp) == ns(stamp))
        until(lambda: statuses and statuses[-1].global_trusted)
        normal_start = len(warnings)
        delays = []
        for sequence in range(2, 32):
            stamp = set_time(sequence)
            send_frame(sequence)
            spin(node, 0.04)
            assert ns(outputs[-1].header.stamp) < ns(
                stamp
            ), "used older TF as current TF"
            tf_sent = time.monotonic()
            send_tf(stamp)
            until(lambda: ns(outputs[-1].header.stamp) == ns(stamp), 0.4)
            delays.append(time.monotonic() - tf_sent)
            until(lambda: transforms and ns(transforms[-1].header.stamp) == ns(stamp))
            until(
                lambda: statuses[-1].global_trusted
                and ns(statuses[-1].pose_stamp) == ns(stamp)
            )
        report["normal_tf_warnings"] = [
            m for m in warnings[normal_start:] if "Navigation TF" in m
        ]
        report["normal_outputs"] = len(outputs) - 1
        report["tf_to_output_wall_max_s"] = max(delays)

        # ROS 时间暂停，仍须按墙钟淘汰缺 TF 的帧并撤销可信状态。
        missing_stamp = set_time(32)
        send_frame(32)
        spin(node, 0.7)
        assert ns(outputs[-1].header.stamp) < ns(missing_stamp)
        until(lambda: not statuses[-1].global_trusted)

        def expired():
            return bool(diagnostics) and any(
                v.key == "navigation_tf_expired" and int(v.value) >= 1
                for s in diagnostics[-1].status
                for v in s.values
            )

        until(expired)
        assert (
            diagnostics[-1].status[0].level == DiagnosticStatus.WARN
        ), "TF timeout absent from diagnostics"
        report["stalled_diagnostics"] = {
            v.key: v.value
            for v in diagnostics[-1].status[0].values
            if v.key.startswith("navigation_")
        }
        send_tf(missing_stamp)
        spin(node, 0.1)
        assert ns(outputs[-1].header.stamp) < ns(missing_stamp), "expired frame revived"
        stamp = set_time(33)
        send_tf(stamp)
        spin(node, 0.05)
        send_frame(33)
        until(lambda: ns(outputs[-1].header.stamp) == ns(stamp))
        until(lambda: statuses[-1].global_trusted)
        report["recovery_logged"] = (
            "Navigation TF recovered" in (args.output / "backend.log").read_text()
        )
        report["stall_warned"] = any(
            "Navigation TF wait expired" in m for m in warnings
        )
        report["recovered"] = True
        report["source_duration_s"] = 3.2
        assert not report["normal_tf_warnings"], report["normal_tf_warnings"]
        assert report["normal_outputs"] == 30, report
        assert report["stall_warned"], "missing TF expired silently"
        assert report["recovery_logged"], "TF recovery was not recorded"
        report["passed"] = True
    finally:
        stop(proc)
        report["wall_duration_s"] = time.monotonic() - started
        report["backend_returncode"] = proc.returncode
        (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    assert proc.returncode == 0, proc.returncode


if __name__ == "__main__":
    main()
