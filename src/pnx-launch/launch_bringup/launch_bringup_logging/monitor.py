"""Read-only ROS observer for navigation state and post-run diagnosis."""

from collections import Counter, deque
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.msg import TransitionEvent
import rclpy
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rm27_localization_interfaces.msg import LocalizationStatus
from ros_interfaces.msg import NavigationState
import yaml

from .session import file_logger


COLORS = {
    "INIT": 36,
    "WAIT_GOAL": 34,
    "GENERATE_TRAJ": 33,
    "FOLLOW_TRAJ": 32,
    "RECOVERING": 35,
    "INITIALIZING": 36,
    "NORMAL": 32,
    "OBS_DEGRADED": 33,
    "SUSPECT": 35,
    "LOST": 31,
    "BLOCKED": 31,
    "READY": 32,
    "TRACKING": 32,
    "STALE": 31,
}
GOALS = {getattr(GoalStatus, key): key[7:] for key in dir(GoalStatus) if key.startswith("STATUS_")}
PLAN_TOPIC = "/planner_server/fsm_state"
GATE_TOPIC = "/fake_vel_transform/input_gate"
MPC_TOPIC = "/controller_server/mpc_state"
STATE_TOPICS = {"PLAN": PLAN_TOPIC, "GATE": GATE_TOPIC, "MPC": MPC_TOPIC}


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def record(logger, **data):
    logger.info(
        json.dumps(
            dict(wall_ns=time.time_ns(), steady_ns=time.monotonic_ns(), **data),
            ensure_ascii=False,
            separators=(",", ":"),
        )
    )


def resource_info(run, meta):
    paths = {
        "map": Path(meta["map"]),
        "pcd": Path(meta["prior_pcd_file"]),
        "map_manifest": Path(meta["map_bundle"]) / "manifest.yaml",
    }
    try:
        paths["image"] = paths["map"].parent / yaml.safe_load(paths["map"].read_text())["image"]
    except (OSError, TypeError, KeyError, yaml.YAMLError):
        pass
    if (run / "livox.yaml").is_file():
        driver = yaml.safe_load((run / "livox.yaml").read_text()) or {}
        device_config = (
            driver.get("livox_ros_driver2", {}).get("ros__parameters", {}).get("user_config_path")
        )
        if device_config:
            paths["livox_config"] = Path(device_config)
    info = {}
    for name, path in paths.items():
        try:
            with path.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            info[name] = {"path": str(path), "sha256": digest}
        except OSError as exc:
            info[name] = {"path": str(path), "error": str(exc)}
    try:
        info["source_checkout_commit"] = subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=Path(__file__).resolve().parent,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2,
        ).strip()
        info["source_checkout_dirty"] = bool(
            subprocess.check_output(
                ["git", "status", "--porcelain"],
                cwd=Path(__file__).resolve().parent,
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=3,
            ).strip()
        )
    except (OSError, subprocess.SubprocessError):
        info.setdefault("source_checkout_commit", None)
        info["source_checkout_dirty"] = None
    tmp = run / "resources.tmp"
    tmp.write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(run / "resources.json")


class Monitor(Node):
    def __init__(self, run, *, context=None):
        super().__init__("navigation_monitor", context=context)
        meta = json.loads((run / "run.json").read_text())
        self.start_ns = meta["start_steady_ns"]
        self.events = file_logger(run / "events.jsonl", 8 << 20)
        self.metrics = file_logger(run / "metrics.jsonl", 8 << 20)
        self.source = meta["localization_source"]
        self.minco = meta["navigation_mode"] == "minco"
        self.backend = self.source in ("loop", "prior_map", "odometry")
        self.view = {
            "LOC": "WAITING" if self.backend else self.source.upper(),
            "PLAN": "WAITING" if self.minco else "LEGACY",
            "GATE": "WAITING",
        }
        self.last = {}
        self.received = {}
        self.entered = {}
        self.unavailable = set()
        self.recent_edges = {}
        self.gate_blocks = Counter()
        self.diagnostics = {}
        self.goals = {}
        self.color = os.getenv("RM27_STATE_COLOR") == "1"
        retained = QoSProfile(depth=64, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.backend:
            self.create_subscription(
                LocalizationStatus,
                "/rm27_backend/localization_events",
                self.on_localization,
                retained,
            )
            self.create_subscription(
                LocalizationStatus,
                "/rm27_backend/localization_status",
                self.on_heartbeat,
                QoSProfile(depth=1),
            )
            self.create_subscription(DiagnosticArray, "/rm27_backend/diagnostics", self.on_diag, 10)
        if self.source != "ground_truth":
            for topic in ("/point_lio/diagnostics", "/point_lio/input_diagnostics"):
                self.create_subscription(DiagnosticArray, topic, self.on_diag, 10)
        if self.minco:
            self.view["MPC"] = "WAITING"
        for key, topic in STATE_TOPICS.items():
            if key in self.view and (self.minco or key == "GATE"):
                self.create_subscription(
                    NavigationState, topic, lambda msg, key=key: self.on_state(key, msg), retained
                )
        for owner in ("planner_server", "controller_server", "bt_navigator"):
            self.create_subscription(
                TransitionEvent,
                "/" + owner + "/transition_event",
                lambda m, node=owner: self.lifecycle(node, m),
                10,
            )
        self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self.on_goals,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_summary = time.monotonic()
        self.sim_clock = self.get_parameter("use_sim_time").value
        if self.sim_clock:
            self.clock_state = ""
            self.last_ros_ns = 0
            self.clock_advanced_at = time.monotonic()
            self.rollbacks = deque(maxlen=64)
            self.clock_jump = self.get_clock().create_jump_callback(
                JumpThreshold(
                    min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=False
                ),
                post_callback=lambda jump: self.rollbacks.append(jump.delta.nanoseconds),
            )
        self.create_timer(1.0, self.tick, clock=self.wall_clock)
        self.display(f'{meta["deployment"]} {self.source} {meta["navigation_mode"]} | {run}')
        threading.Thread(target=resource_info, args=(run, meta), daemon=True).start()

    def display(self, note):
        fields = []
        for key, state in self.view.items():
            value = "STALE" if key in self.unavailable else state
            color = COLORS.get(value)
            label = f"\033[{color}m{value}\033[0m" if self.color and color else value
            fields.append(f"{key}={label}")
        elapsed = (time.monotonic_ns() - self.start_ns) / 1e9
        if note:
            fields.append(note)
        print(f'[NAV] +{elapsed:.1f}s {" | ".join(fields)}', flush=True)

    def change(self, key, state, reason, stamp, *, details, previous=None, force=False):
        signature = (state, reason, details)
        old = self.view[key]
        if not force and self.last.get(key) == signature:
            return
        self.last[key] = signature
        now = time.monotonic()
        duration = round(now - self.entered[key], 3) if key in self.entered else None
        if old != state or key not in self.entered:
            self.entered[key] = now
        self.view[key] = state
        record(
            self.events,
            event="state",
            machine=key,
            previous=old if previous is None else previous,
            state=state,
            reason=reason,
            stamp_ns=stamp,
            observed_state_age_s=duration,
            **details,
        )
        # Flag changes stay in the event stream even when the FSM state is unchanged.
        if key in ("LOC", "PLAN") and old != state:
            edge = (key, old, state, reason)
            self.recent_edges = {k: t for k, t in self.recent_edges.items() if now - t < 3}
            if edge not in self.recent_edges:
                self.recent_edges[edge] = now
                self.display(f"{key} {old} → {state} | {reason}")
        elif key == "GATE" and state == "BLOCKED" and old != "BLOCKED":
            self.gate_blocks[reason] += 1

    def on_state(self, key, msg):
        self.received[key] = time.monotonic()
        self.change(
            key,
            msg.state,
            msg.reason,
            ns(msg.header.stamp),
            previous=msg.previous,
            details={"sequence": msg.sequence, "session": msg.session},
            force=True,
        )

    def on_heartbeat(self, _msg):
        self.received["LOC"] = time.monotonic()

    def on_localization(self, msg):
        details = {
            name: getattr(msg, name)
            for name in (
                "instance_id",
                "epoch",
                "segment",
                "generation",
                "map_ready",
                "global_trusted",
                "tf_published",
                "frozen",
            )
        }
        details["pose_stamp_ns"] = ns(msg.pose_stamp)
        self.change("LOC", msg.state, msg.reason, ns(msg.header.stamp), details=details)

    def lifecycle(self, node, msg):
        record(
            self.events,
            event="lifecycle",
            node=node,
            previous=msg.start_state.label,
            state=msg.goal_state.label,
            stamp_ns=msg.timestamp,
        )
        if node == "planner_server":
            if not self.minco:
                self.view["PLAN"] = "LEGACY/" + msg.goal_state.label
            self.display(f"{node} {msg.start_state.label} → {msg.goal_state.label}")

    def on_goals(self, msg):
        current = {}
        for item in msg.status_list:
            uid = bytes(item.goal_info.goal_id.uuid).hex()
            status = GOALS.get(item.status, str(item.status))
            current[uid] = status
            if status != self.goals.get(uid):
                record(
                    self.events,
                    event="goal",
                    goal_id=uid,
                    state=status,
                    goal_stamp_ns=ns(item.goal_info.stamp),
                    ros_ns=self.get_clock().now().nanoseconds,
                )
                self.display(f"goal {uid[:8]} {status}")
        self.goals = current

    def on_diag(self, msg):
        for item in msg.status:
            level = (
                int.from_bytes(item.level, "little")
                if isinstance(item.level, bytes)
                else int(item.level)
            )
            sample = self.diagnostics.setdefault(item.name, {"samples": 0, "worst_level": 0})
            if sample.get("level") != level or (level and sample.get("message") != item.message):
                if item.name in ("point_lio/lidar_input", "point_lio/imu_input"):
                    self.display(f"{item.name} {item.message}")
                record(
                    self.events,
                    event="diagnostic",
                    name=item.name,
                    level=level,
                    message=item.message,
                    stamp_ns=ns(msg.header.stamp),
                )
            values = {pair.key: pair.value for pair in item.values}
            ranges = sample.setdefault("ranges", {})
            for key in (
                "receive_hz",
                "receive_age_s",
                "processing_ms",
                "effective_points",
                "lidar_queue",
                "imu_queue",
                "navigation_tf_wait_ms",
            ):
                if key in values:
                    try:
                        value = float(values[key])
                    except ValueError:
                        continue
                    if math.isfinite(value):
                        low, high = ranges.get(key, (value, value))
                        ranges[key] = (min(low, value), max(high, value))
            sample.update(
                samples=sample["samples"] + 1,
                worst_level=max(level, sample["worst_level"]),
                level=level,
                message=item.message,
                stamp_ns=ns(msg.header.stamp),
                values=values,
            )

    def observe_clock(self, now):
        stamp = self.get_clock().now().nanoseconds
        while self.rollbacks:
            delta = self.rollbacks.popleft()
            record(
                self.events, event="clock", state="BACKWARD", delta_ns=delta, observed_ros_ns=stamp
            )
            self.display(f"simulation clock moved back {delta / 1e9:.3f}s")
        if stamp != self.last_ros_ns:
            self.last_ros_ns = stamp
            self.clock_advanced_at = now
        state = (
            "WAIT_CLOCK"
            if not stamp
            else ("STALLED" if now - self.clock_advanced_at >= 2 else "ADVANCING")
        )
        if state != self.clock_state:
            self.clock_state = state
            record(self.events, event="clock", state=state, observed_ros_ns=stamp)
            self.display("simulation clock " + state)

    def tick(self):
        now = time.monotonic()
        if self.sim_clock:
            self.observe_clock(now)
        for key in list(self.last):
            if key == "LOC":
                missing = now - self.received.get(key, self.entered[key]) > 2
            else:
                missing = self.count_publishers(STATE_TOPICS[key]) == 0
            if missing != (key in self.unavailable):
                if missing:
                    self.unavailable.add(key)
                else:
                    self.unavailable.discard(key)
                record(self.events, event="source", machine=key, available=not missing)
                self.display(f"{key} source {'unavailable' if missing else 'available'}")
        note = self.status_summary()
        if self.gate_blocks:
            counts = ", ".join(f"{reason} ×{count}" for reason, count in self.gate_blocks.items())
            note = " | ".join(filter(None, (note, "期间底盘拦停 " + counts)))
            self.gate_blocks.clear()
        self.display(note)
        if now - self.last_summary >= 5:
            self.flush_metrics()
            self.last_summary = now

    def status_summary(self):
        parts = []
        if self.view.get("PLAN") == "WAIT_GOAL":
            parts.append("等待导航目标")
        if self.source == "loop":
            parts.append("loop/unverified-anchor")
        if "LOC" in self.last:
            _, _, data = self.last["LOC"]
            if not data["global_trusted"] or not data["tf_published"]:
                parts.extend(
                    (f'trusted={int(data["global_trusted"])}', f'tf={int(data["tf_published"])}')
                )
        if self.view["GATE"] == "BLOCKED":
            parts.append(self.last["GATE"][1])
        if self.view.get("MPC") == "BLOCKED":
            reason = self.last["MPC"][1]
            if self.view.get("PLAN") != "WAIT_GOAL" or reason != "BLOCK_COMMAND":
                parts.append("mpc=" + reason)
        return " ".join(parts)

    def flush_metrics(self):
        for name, sample in self.diagnostics.items():
            if sample["samples"]:
                record(self.metrics, name=name, **sample)
                sample.update(samples=0, worst_level=0, ranges={})


def main():
    import sys

    args = rclpy.utilities.remove_ros_args(sys.argv)
    rclpy.init()
    node = Monitor(Path(args[1]))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.flush_metrics()
        node.destroy_node()
        rclpy.try_shutdown()
