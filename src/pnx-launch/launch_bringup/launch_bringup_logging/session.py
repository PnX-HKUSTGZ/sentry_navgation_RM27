"""Navigation run directory and launch-side records shared by both deployments."""

import json
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time

from launch import logging as launch_logging
from launch.actions import (
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
from launch_ros.actions import Node
import yaml


def console_color():
    if "NO_COLOR" in os.environ:
        return "0"
    return os.environ.get("RCUTILS_COLORIZED_OUTPUT", "1" if sys.stdout.isatty() else "0")


def file_logger(path, size):
    logger = logging.Logger(str(path))
    handler = RotatingFileHandler(path, maxBytes=size, backupCount=2, encoding="utf-8")
    logger.addHandler(handler)
    return logger


def begin_session(context, deployment=None):
    conf = context.launch_configurations
    if conf.get("navigation_run_dir"):
        return []
    base = Path(launch_logging.launch_config.log_dir)
    run = Path(tempfile.mkdtemp(prefix="navigation-", dir=base))
    manifest = {
        key: conf.get(key)
        for key in ("world", "navigation_mode", "localization_mode", "use_sim_time", "params_file")
    }
    manifest.update(
        run_id=run.name,
        deployment=deployment or conf["deployment"],
        stage="starting",
        start_wall_ns=time.time_ns(),
        start_steady_ns=time.monotonic_ns(),
        ros_domain=context.environment.get("ROS_DOMAIN_ID", "0"),
    )
    if "nav_world" in conf:
        manifest["simulation_world"] = conf["world"]
    (run / "run.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")

    processes = file_logger(run / "processes.jsonl", 2 << 20)
    raw = file_logger(run / "raw.log", 8 << 20)
    buffers = {}
    ansi = re.compile(rb"\x1b\[[0-?]*[ -/]*[@-~]")

    def output(event):
        key = (event.process_name, event.from_stderr)
        data = buffers.pop(key, b"") + event.text
        lines = data.split(b"\n")
        tail = lines.pop()
        if len(tail) > 65536:
            lines.append(tail)
        elif tail:
            buffers[key] = tail
        for line in lines:
            raw.info(
                "%d [%s] %s",
                time.time_ns(),
                event.process_name,
                ansi.sub(b"", line).decode(errors="replace"),
            )

    def process(event, _context):
        record = {"wall_ns": time.time_ns(), "steady_ns": time.monotonic_ns()}
        if hasattr(event, "pid"):
            record.update(process=event.process_name, pid=event.pid)
        if hasattr(event, "returncode"):
            record.update(event="exit", returncode=event.returncode)
            for stderr in (True, False):
                tail = buffers.pop((event.process_name, stderr), b"")
                if tail:
                    raw.info(
                        "%d [%s] %s",
                        record["wall_ns"],
                        event.process_name,
                        ansi.sub(b"", tail).decode(errors="replace"),
                    )
        elif hasattr(event, "reason"):
            record.update(event="shutdown", reason=event.reason)
        else:
            record.update(event="start", command=event.cmd)
        processes.info(json.dumps(record, ensure_ascii=False))

    return [
        RegisterEventHandler(OnProcessStart(on_start=process)),
        RegisterEventHandler(OnProcessExit(on_exit=process)),
        RegisterEventHandler(OnShutdown(on_shutdown=process)),
        RegisterEventHandler(OnProcessIO(on_stdout=output, on_stderr=output)),
        SetLaunchConfiguration("navigation_run_dir", str(run)),
        SetEnvironmentVariable("RM27_NAV_LOG_DIR", str(run)),
        LogInfo(msg=f"Navigation logs: {run}"),
    ]


def start_monitor(context):
    conf = context.launch_configurations
    run = Path(conf["navigation_run_dir"])
    manifest = json.loads((run / "run.json").read_text())
    selected = Path(conf["params_file"])
    backend = (
        (yaml.safe_load(selected.read_text()) or {})
        .get("rm27_backend", {})
        .get("ros__parameters", {})
    )
    source = conf["localization_mode"].lower()
    if conf["slam"].lower() in {"1", "true", "on", "yes"}:
        source = "slam"
    elif conf["use_ground_truth_odom"].lower() in {"1", "true", "on", "yes"}:
        source = "ground_truth"
    elif source == "auto":
        source = str(backend.get("constraint.mode", "prior_map")).strip().lower()
    manifest.update(
        {
            key: conf.get(key)
            for key in (
                "deployment",
                "world",
                "navigation_mode",
                "localization_mode",
                "use_sim_time",
                "slam",
                "map",
                "prior_pcd_file",
                "use_composition",
                "enable_legacy_terrain",
            )
        }
    )
    manifest.update(
        stage="navigation",
        selected_profile=str(selected),
        localization_source=source,
        map_bundle=backend.get("recovery.map_bundle") or conf["prior_pcd_file"] + ".rm27",
    )
    temp = run / "run.tmp"
    temp.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
    temp.replace(run / "run.json")
    return [
        Node(
            package="launch_bringup",
            executable="navigation_monitor",
            output="screen",
            arguments=[str(run)],
            additional_env={"RM27_STATE_COLOR": console_color()},
            parameters=[
                {"use_sim_time": conf["use_sim_time"].lower() in {"true", "1", "on", "yes"}}
            ],
        ),
    ]


def save_parameters(context, name, parameters=None, overrides=None):
    directory = context.launch_configurations.get("navigation_run_dir")
    if directory:
        path = Path(directory)
        if parameters is not None:
            shutil.copyfile(parameters.evaluate(context), path / (name + ".yaml"))
        if overrides:
            values = {
                key: value.perform(context) if hasattr(value, "perform") else value
                for key, value in overrides.items()
            }
            (path / (name + "-overrides.yaml")).write_text(yaml.safe_dump(values))


def save_livox_parameters(context, parameters):
    run = Path(context.launch_configurations["navigation_run_dir"])
    config = yaml.safe_load(parameters.evaluate(context).read_text()) or {}
    driver = config.get("livox_ros_driver2")
    if driver:
        (run / "livox.yaml").write_text(yaml.safe_dump({"livox_ros_driver2": driver}))


def performance_paths(context, filename):
    """Route standard CSV destinations into this run, respecting explicit custom paths."""
    directory = context.launch_configurations.get("navigation_run_dir")
    if not directory:
        return filename
    run = Path(directory)
    profile = yaml.safe_load(Path(filename).read_text())
    standard_paths = {
        f"/tmp/rm27_{name}_{deployment}{suffix}.csv"
        for deployment in ("reality", "simulation")
        for name, suffix in (
            ("minco_mpc", ""),
            ("minco_planner", ""),
            ("rog_map", "_summary"),
            ("rog_map", "_detailed"),
        )
    }
    owners = {
        "MincoMpc.performance",
        "MincoPlanner.performance",
        "MincoPlanner.rog_map.performance",
    }

    def route(parameters, prefix=""):
        for key, value in parameters.items():
            path = prefix + key
            if isinstance(value, dict):
                route(value, path + ".")
            else:
                owner, _, field = path.rpartition(".")
                if owner in owners:
                    if field == "run_id" and value == "":
                        parameters[key] = run.name
                    elif (
                        field.endswith("_csv_path")
                        and isinstance(value, str)
                        and value in standard_paths
                    ):
                        parameters[key] = str(run / Path(value).name)

    for node_name in ("planner_server", "controller_server"):
        route(profile[node_name]["ros__parameters"])
    # RewrittenYaml consumes an intermediate path. Only the resolved navigation.yaml is archived.
    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".yaml", prefix="rm27_perf_", delete=False
    ) as stream:
        yaml.safe_dump(profile, stream, sort_keys=False)
    context.register_event_handler(
        OnShutdown(on_shutdown=lambda *_: Path(stream.name).unlink(missing_ok=True))
    )
    return stream.name
