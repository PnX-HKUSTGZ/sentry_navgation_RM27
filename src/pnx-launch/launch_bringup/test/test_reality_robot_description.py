"""实车车体描述须与仿真车体一致；MID360 安装旋转只能由驱动施加一次。"""

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import xacro
import yaml

SRC = Path(__file__).resolve().parents[3]
REAL_XACRO = SRC / "pnx-launch/sentry_robot_description/urdf/sentry_robot.urdf.xacro"
SIM_XACRO = SRC / "pnx-stimulation/rm_27_stimulation/urdf/simulation_waking_robot.xacro"
BRINGUP = SRC / "pnx-launch/launch_bringup/config"
SENSOR_JOINTS = {"left_mid360_joint", "imu_joint"}


def _joints(path):
    robot = ET.fromstring(xacro.process_file(str(path)).toxml())
    joints = {}
    for joint in robot.findall("joint"):
        origin = joint.find("origin")
        xyz = origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
        rpy = origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
        axis = joint.find("axis")
        joints[joint.get("name")] = {
            "type": joint.get("type"),
            "parent": joint.find("parent").get("link"),
            "child": joint.find("child").get("link"),
            "xyz": np.fromstring(xyz, sep=" "),
            "rpy": np.fromstring(rpy, sep=" "),
            "axis": None if axis is None else axis.get("xyz"),
        }
    return robot, joints


def test_reality_description_matches_simulation_body_and_moving_gimbal():
    real_robot, real = _joints(REAL_XACRO)
    _, sim = _joints(SIM_XACRO)
    assert set(real) == set(sim)
    for name, sim_joint in sim.items():
        real_joint = real[name]
        for key in ("type", "parent", "child"):
            assert real_joint[key] == sim_joint[key], (name, key)
        if sim_joint["type"] != "fixed":
            assert real_joint["axis"] == sim_joint["axis"], name
        np.testing.assert_allclose(real_joint["xyz"], sim_joint["xyz"], atol=1e-6)
        if name not in SENSOR_JOINTS:
            np.testing.assert_allclose(real_joint["rpy"], sim_joint["rpy"], atol=1e-6)
    assert real["gimbal_yaw_joint"]["type"] == "continuous"
    assert real["gimbal_roll_joint"]["type"] == "revolute"
    for mesh in real_robot.iter("mesh"):
        filename = mesh.get("filename")
        assert filename.startswith("package://sentry_robot_description/meshes/")
        assert (SRC / "pnx-launch/sentry_robot_description" /
                filename.split("sentry_robot_description/", 1)[1]).is_file()


def test_mid360_mount_rotation_is_applied_once_by_the_driver():
    _, real = _joints(REAL_XACRO)
    _, sim = _joints(SIM_XACRO)
    driver = json.loads((BRINGUP / "reality/mid360_user_config.json").read_text())
    extrinsic = driver["lidar_configs"][0]["extrinsic_parameter"]
    sim_roll, sim_pitch, sim_yaw = sim["left_mid360_joint"]["rpy"]
    assert math.radians(extrinsic["roll"]) == pytest.approx(sim_roll, abs=1e-6)
    assert math.radians(extrinsic["pitch"]) == pytest.approx(sim_pitch, abs=1e-6)
    assert math.radians(extrinsic["yaw"]) == pytest.approx(sim_yaw, abs=1e-6)
    for name in SENSOR_JOINTS:
        np.testing.assert_allclose(real[name]["rpy"], 0.0, atol=1e-9)

    # 驱动以同一旋转作用于 IMU，Point-LIO 的雷达-IMU 平移须在旋转后坐标系表达。
    reality = yaml.safe_load((BRINGUP / "reality/minco_params.yaml").read_text())
    mapping = reality["point_lio"]["ros__parameters"]["mapping"]
    np.testing.assert_allclose(mapping["extrinsic_R"], np.eye(3).ravel())
    c, s = math.cos(sim_roll), math.sin(sim_roll)
    rotation = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    raw_lidar_in_imu = np.array([-0.011, -0.02329, 0.04412])
    np.testing.assert_allclose(
        mapping["extrinsic_T"], rotation @ raw_lidar_in_imu, atol=5e-5)
