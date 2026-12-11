import json
import time
import uuid

from launch import LaunchContext
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rm27_localization_interfaces.msg import LocalizationStatus
from ros_interfaces.msg import NavigationState
import pytest
import yaml

from launch_bringup_logging.monitor import GATE_TOPIC, MPC_TOPIC, PLAN_TOPIC, Monitor
from launch_bringup_logging.session import performance_paths


def test_retained_transitions_console_and_disk(tmp_path, monkeypatch, capsys):
    # Remap all test publishers; never inject synthetic status on the robot's topics.
    prefix = "/log_test_" + uuid.uuid4().hex
    topics = [
        GATE_TOPIC,
        MPC_TOPIC,
        PLAN_TOPIC,
        "/rm27_backend/localization_events",
        "/rm27_backend/localization_status",
        "/point_lio/diagnostics",
        "/point_lio/input_diagnostics",
        "/rm27_backend/diagnostics",
        "/navigate_to_pose/_action/status",
    ]
    topics.extend(
        f"/{name}/transition_event"
        for name in ("planner_server", "controller_server", "bt_navigator")
    )
    args = ["--ros-args"]
    for topic in topics:
        args.extend(["-r", topic + ":=" + prefix + topic])
    context = Context()
    context.init(args=args)
    node = Node("test_log_source", context=context)
    executor = SingleThreadedExecutor(context=context)
    qos = QoSProfile(depth=64, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    loc = node.create_publisher(LocalizationStatus, "/rm27_backend/localization_events", qos)
    planner = node.create_publisher(NavigationState, PLAN_TOPIC, qos)
    gate = node.create_publisher(NavigationState, GATE_TOPIC, qos)
    mpc = node.create_publisher(NavigationState, MPC_TOPIC, qos)
    states = ["INITIALIZING", "NORMAL", "OBS_DEGRADED", "SUSPECT", "LOST"]
    plans = ["INIT", "WAIT_GOAL", "GENERATE_TRAJ", "FOLLOW_TRAJ", "RECOVERING"]
    monkeypatch.setenv("RM27_STATE_COLOR", "1")
    (tmp_path / "run.json").write_text(
        json.dumps(
            {
                "deployment": "simulation",
                "navigation_mode": "minco",
                "localization_source": "prior_map",
                "start_steady_ns": time.monotonic_ns(),
                "map": str(tmp_path / "map.yaml"),
                "prior_pcd_file": str(tmp_path / "map.pcd"),
                "map_bundle": str(tmp_path / "bundle"),
            }
        )
    )
    monitor = None
    try:
        # A late subscriber must see even transitions that happened in the same clock tick.
        for i, state in enumerate(states):
            loc.publish(LocalizationStatus(state=state, reason="evidence", generation=i + 1))
        loc.publish(LocalizationStatus(state="LOST", reason="frontend reset", generation=6))
        for i, state in enumerate(plans):
            planner.publish(
                NavigationState(
                    previous=plans[i - 1] if i else "",
                    state=state,
                    reason="transition",
                    sequence=i + 1,
                    session=91,
                )
            )
        for i, reason in enumerate(("STATUS_TIMEOUT", "WAIT_NEW_PLAN", "INPUTS_READY")):
            gate.publish(
                NavigationState(
                    state="READY" if i == 2 else "BLOCKED", reason=reason, sequence=i + 1
                )
            )
        mpc.publish(
            NavigationState(state="BLOCKED", reason="BLOCK_COMMAND", sequence=1, session=91)
        )
        monitor = Monitor(tmp_path, context=context)
        executor.add_node(monitor)
        deadline = time.monotonic() + 7
        while time.monotonic() < deadline and (
            monitor.view != {"LOC": "LOST", "PLAN": "RECOVERING", "GATE": "READY", "MPC": "BLOCKED"}
            or monitor.last["LOC"][1] != "frontend reset"
        ):
            executor.spin_once(timeout_sec=0.1)
        events = [json.loads(row) for row in (tmp_path / "events.jsonl").read_text().splitlines()]
        assert [e["state"] for e in events if e.get("machine") == "LOC"] == states + ["LOST"]
        assert [e["state"] for e in events if e.get("machine") == "PLAN"] == plans
        assert [e["reason"] for e in events if e.get("machine") == "GATE"] == [
            "STATUS_TIMEOUT",
            "WAIT_NEW_PLAN",
            "INPUTS_READY",
        ]
        assert [e["reason"] for e in events if e.get("machine") == "MPC"] == ["BLOCK_COMMAND"]
        assert all(e["session"] == 91 for e in events if e.get("machine") == "PLAN")
        console = capsys.readouterr().out
        assert all(f"m{name}\033[0m" in console for name in states + plans)
        assert "\033" not in (tmp_path / "events.jsonl").read_text()
        monitor.color = False
        monitor.display("test redirect")
        assert "LOC=LOST | PLAN=RECOVERING | GATE=READY" in capsys.readouterr().out

        # A rapidly rejected recovery must stay fully reconstructible without filling the screen.
        for i in range(12):
            monitor.on_state(
                "PLAN",
                NavigationState(
                    state="GENERATE_TRAJ" if i % 2 == 0 else "RECOVERING",
                    reason="retry",
                    sequence=6 + i,
                    session=91,
                ),
            )
        assert capsys.readouterr().out.count("[NAV]") <= 2
        transitions = [
            json.loads(line) for line in (tmp_path / "events.jsonl").read_text().splitlines()
        ]
        assert sum(e.get("reason") == "retry" for e in transitions) == 12

        # The foreground timer keeps reporting while the FSM is idle. Changes to
        # trust or a momentary stop must not invent a transition from NORMAL to NORMAL.
        monitor.on_state("PLAN", NavigationState(state="WAIT_GOAL", reason="CANCEL_GOAL"))
        monitor.on_localization(LocalizationStatus(state="NORMAL", global_trusted=True))
        monitor.on_heartbeat(None)
        monitor.tick()
        capsys.readouterr()
        monitor.on_localization(LocalizationStatus(state="NORMAL", global_trusted=False))
        monitor.on_state("GATE", NavigationState(state="BLOCKED", reason="STATUS_STAMP_INVALID"))
        monitor.on_localization(LocalizationStatus(state="NORMAL", global_trusted=True))
        monitor.on_state("GATE", NavigationState(state="READY", reason="INPUTS_READY"))
        heartbeat = next(t for t in monitor.timers if t.callback == monitor.tick)
        assert heartbeat.timer_period_ns == 1_000_000_000
        heartbeat.callback()
        heartbeat.callback()
        console = capsys.readouterr().out
        assert console.count("等待导航目标") == 2
        assert "NORMAL → NORMAL" not in console
        assert console.count("期间底盘拦停 STATUS_STAMP_INVALID ×1") == 1
        details = [json.loads(row) for row in (tmp_path / "events.jsonl").read_text().splitlines()]
        assert [e["global_trusted"] for e in details if e.get("state") == "NORMAL"][-2:] == [
            False, True
        ]

        for freq in (10, 0, 10):
            status = DiagnosticStatus(
                name="point_lio/lidar_input",
                message="ok" if freq else "gap",
                level=DiagnosticStatus.OK if freq else DiagnosticStatus.WARN,
                values=[KeyValue(key="receive_hz", value=str(freq))],
            )
            monitor.on_diag(DiagnosticArray(status=[status]))
        monitor.flush_metrics()
        row = json.loads((tmp_path / "metrics.jsonl").read_text())
        assert (row["samples"], row["worst_level"], row["ranges"]["receive_hz"]) == (3, 1, [0, 10])
    finally:
        executor.shutdown()
        if monitor is not None:
            monitor.destroy_node()
        node.destroy_node()
        context.try_shutdown()


@pytest.mark.parametrize("deployment", ["reality", "simulation"])
def test_csv_paths_are_unique_and_allow_explicit_override(deployment, tmp_path):
    from pathlib import Path

    profile = Path(__file__).resolve().parents[1] / "config" / deployment / "minco_params.yaml"
    data = yaml.safe_load(profile.read_text())
    data["controller_server"]["ros__parameters"]["MincoMpc"]["performance"][
        "mpc_csv_path"
    ] = "/tmp/rm27_custom.csv"
    source = tmp_path / "input.yaml"
    source.write_text(yaml.safe_dump(data))
    for run in [tmp_path / "first", tmp_path / "second"]:
        run.mkdir()
        ctx = LaunchContext()
        ctx.launch_configurations["navigation_run_dir"] = str(run)
        rewritten = Path(performance_paths(ctx, str(source)))
        try:
            params = yaml.safe_load(rewritten.read_text())
        finally:
            rewritten.unlink()
        planner = params["planner_server"]["ros__parameters"]["MincoPlanner"]
        assert planner["rog_map"]["performance"]["print_enable"]
        assert planner["rog_map"]["performance"]["summary_rate"] == 1.0
        assert planner["performance"]["run_id"] == run.name
        assert Path(planner["performance"]["minco_csv_path"]).parent == run
        assert Path(planner["rog_map"]["performance"]["summary_csv_path"]).parent == run
        assert (
            params["controller_server"]["ros__parameters"]["MincoMpc"]["performance"][
                "mpc_csv_path"
            ]
            == "/tmp/rm27_custom.csv"
        )


@pytest.mark.parametrize(
    "mode,profile,expected_source",
    [("minco", "minco_params.yaml", "odometry"), ("legacy", "nav2_params.yaml", "prior_map")],
)
def test_real_launch_archives_the_selected_driver_without_starting_it(
    tmp_path, monkeypatch, mode, profile, expected_source
):
    from pathlib import Path
    from types import SimpleNamespace
    from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_bringup_logging import session

    root = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(
        session,
        "launch_logging",
        SimpleNamespace(launch_config=SimpleNamespace(log_dir=str(tmp_path))),
    )
    ctx = LaunchContext()
    ctx.launch_configurations["navigation_mode"] = mode
    description = PythonLaunchDescriptionSource(
        str(root / "launch/rm_navigation_reality_launch.py")
    ).get_launch_description(ctx)
    for action in description.entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            for child in action.execute(ctx) or []:
                if isinstance(child, SetLaunchConfiguration):
                    child.execute(ctx)
    directory = Path(ctx.launch_configurations["navigation_run_dir"])
    assert session.begin_session(ctx) == []
    assert len(list(tmp_path.glob("navigation-*"))) == 1
    assert Path(ctx.launch_configurations["params_file"]).name == profile
    driver = yaml.safe_load((directory / "livox.yaml").read_text())["livox_ros_driver2"][
        "ros__parameters"
    ]
    assert Path(driver["user_config_path"]).is_file()
    ctx.launch_configurations.update(deployment="reality", use_ground_truth_odom="false")
    session.start_monitor(ctx)
    run = json.loads((directory / "run.json").read_text())
    assert (run["deployment"], run["localization_source"], run["navigation_mode"]) == (
        "reality",
        expected_source,
        mode,
    )
