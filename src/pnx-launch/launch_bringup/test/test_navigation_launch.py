# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import ast
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import struct
import subprocess
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions


BRINGUP_DIR = Path(__file__).resolve().parents[1]
SOURCE_DIR = BRINGUP_DIR.parents[1]
SIMULATION_DIR = SOURCE_DIR / "pnx-stimulation" / "rm_27_stimulation"
LAUNCH_FILE = BRINGUP_DIR / "launch" / "navigation_launch.py"
REALITY_LAUNCH_FILE = BRINGUP_DIR / "launch" / "rm_navigation_reality_launch.py"
SIMULATION_LAUNCH_FILE = BRINGUP_DIR / "launch" / "rm_navigation_simulation_launch.py"
BRINGUP_LAUNCH_FILE = BRINGUP_DIR / "launch" / "bringup_launch.py"
SLAM_LAUNCH_FILE = BRINGUP_DIR / "launch" / "slam_launch.py"
RMUC2026_MAP = BRINGUP_DIR / "map" / "simulation" / "RMUC2027.yaml"
RMUC2026_ELEVATION_GENERATOR = BRINGUP_DIR / "tools" / "generate_rmuc2026_elevation.py"
RMUC2026_STL = (
    SIMULATION_DIR
    / "meshes"
    / "RMUC2026_world"
    / "meshes"
    / "RMUC2026.stl"
)
RMUC2026_WORLD = (
    SIMULATION_DIR
    / "world"
    / "RMUC2027_world"
    / "RMUC2027_world.world"
)
SIMULATION_ROBOT_XACRO = (
    SIMULATION_DIR / "urdf" / "simulation_waking_robot.xacro"
)
HIGHBAY_MAP = BRINGUP_DIR / "map" / "reality" / "highbay.yaml"
TUNNEL_RAMP_MAP = BRINGUP_DIR / "map" / "simulation" / "tunnel_ramp_test.yaml"
TUNNEL_RAMP_WORLD = (
    SIMULATION_DIR
    / "world"
    / "tunnel_ramp_test"
    / "tunnel_ramp_test.world"
)


def load_navigation_launch():
    spec = importlib.util.spec_from_file_location("rm27_navigation_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def load_launch(path, module_name):
    spec = importlib.util.spec_from_file_location(module_name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def load_rmuc2026_elevation_generator():
    return load_launch(RMUC2026_ELEVATION_GENERATOR, "rmuc2026_elevation_generator")


def make_context(deployment, mode, map_path=""):
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "namespace": "",
            "navigation_mode": mode,
            "deployment": deployment,
            "enable_legacy_terrain": "auto",
            "use_ground_truth_odom": "true",
            "params_file": str(
                BRINGUP_DIR / "config" / deployment / "nav2_params.yaml"
            ),
            "map": map_path,
            "cmd_vel_smoothed_topic": "cmd_vel_nav2_result",
        }
    )
    return context


def execute_configuration(module, context):
    actions = module._configure_navigation_mode(context, str(BRINGUP_DIR))
    for action in actions:
        action.execute(context)


def _sdf_vector(element, expected_size):
    assert element is not None and element.text is not None
    values = tuple(float(value) for value in element.text.split())
    assert len(values) == expected_size
    return values


def _sdf_box(world, model_name):
    model = world.find(f"./model[@name='{model_name}']")
    assert model is not None
    pose = _sdf_vector(model.find("pose"), 6)
    collision = model.find("./link/collision")
    assert collision is not None
    assert collision.find("pose") is None
    size = _sdf_vector(collision.find("./geometry/box/size"), 3)
    return pose, size


def _support_height(patch, x, y=0.0):
    reference_x, reference_y, reference_z = patch["reference"]
    slope_x, slope_y = patch["slope"]
    return reference_z + slope_x * (x - reference_x) + slope_y * (y - reference_y)


def _read_pgm_header_and_raster(path):
    with path.open("rb") as stream:
        tokens = []
        while len(tokens) < 4:
            line = stream.readline()
            assert line
            if not line.lstrip().startswith(b"#"):
                tokens.extend(line.split())
        magic = tokens[0].decode("ascii")
        width, height, max_value = (int(value) for value in tokens[1:4])
        raster = stream.read()
    return magic, width, height, max_value, raster


def _literal_assignment(path, variable_name):
    tree = ast.parse(path.read_text())
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        if any(
            isinstance(target, ast.Name) and target.id == variable_name
            for target in node.targets
        ):
            return ast.literal_eval(node.value)
    raise AssertionError(f"{variable_name} is not assigned in {path}")


def test_slam_toolbox_owns_dynamic_map_to_odom_transform():
    module = load_launch(SLAM_LAUNCH_FILE, "rm27_slam_launch")
    launch_description = module.generate_launch_description()
    launched_nodes = {
        (entity.node_package, entity.node_executable)
        for entity in launch_description.entities
        if hasattr(entity, "node_package")
    }

    assert ("slam_toolbox", "sync_slam_toolbox_node") in launched_nodes
    assert ("tf2_ros", "static_transform_publisher") not in launched_nodes
    assert _literal_assignment(SLAM_LAUNCH_FILE, "lifecycle_nodes") == [
        "slam_toolbox",
        "map_saver",
    ]
    assert _literal_assignment(SLAM_LAUNCH_FILE, "slam_lifecycle_params") == {
        "use_lifecycle_manager": True
    }

    slam_node = next(
        entity
        for entity in launch_description.entities
        if getattr(entity, "node_package", None) == "slam_toolbox"
    )
    launch_context = LaunchContext()
    additional_env = {
        perform_substitutions(launch_context, name): perform_substitutions(
            launch_context, value
        )
        for name, value in slam_node.additional_env
    }
    library_path = additional_env["LD_LIBRARY_PATH"]
    assert library_path.split(":", maxsplit=1)[0].startswith("/usr/lib/")

    # slam:=true 时 map→odom 只能由 slam_toolbox 发布，两种部署都不能关闭。
    for deployment in ("reality", "simulation"):
        params = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "nav2_params.yaml").read_text()
        )
        slam_params = params["slam_toolbox"]["ros__parameters"]
        assert slam_params["transform_publish_period"] == pytest.approx(0.05)


@pytest.mark.parametrize(
    ("deployment", "expected_name"),
    [("simulation", "RMUC2027.yaml"), ("reality", "highbay.yaml")],
)
def test_empty_map_selects_matching_deployment_default(deployment, expected_name):
    module = load_navigation_launch()
    context = make_context(deployment, "minco")

    execute_configuration(module, context)

    selected = Path(context.launch_configurations["map"])
    assert selected.name == expected_name
    assert selected.parent.name == deployment


@pytest.mark.parametrize("map_path", [RMUC2026_MAP, HIGHBAY_MAP])
def test_flat_default_maps_provide_ground_elevation_support(map_path):
    map_config = yaml.safe_load(map_path.read_text())
    elevation = map_config["ground_elevation"]

    assert elevation["default_height"] == pytest.approx(0.0)
    assert elevation["patches"] == []


def test_rmuc2026_ground_elevation_grid_matches_occupancy_map():
    config = yaml.safe_load(RMUC2026_MAP.read_text())
    elevation = config["ground_elevation"]
    grid = elevation["grid"]
    occupancy_path = RMUC2026_MAP.parent / config["image"]
    elevation_path = RMUC2026_MAP.parent / grid["image"]

    occupancy = _read_pgm_header_and_raster(occupancy_path)
    height_map = _read_pgm_header_and_raster(elevation_path)
    assert occupancy[0] == "P5"
    assert height_map[0] == "P5"
    assert height_map[1:3] == occupancy[1:3] == (583, 300)
    assert height_map[3] == grid["no_data"] == 65535
    assert len(height_map[4]) == 2 * height_map[1] * height_map[2]

    encoded = struct.unpack(f">{height_map[1] * height_map[2]}H", height_map[4])
    supported = [value for value in encoded if value != grid["no_data"]]
    decoded = [grid["offset"] + grid["scale"] * value for value in supported]
    assert len(supported) == 113792
    assert min(decoded) == pytest.approx(0.0, abs=grid["scale"])
    assert max(decoded) == pytest.approx(0.310, abs=grid["scale"])

    def elevation_at(x, y):
        column = math.floor((x - config["origin"][0]) / config["resolution"])
        map_row = math.floor((y - config["origin"][1]) / config["resolution"])
        image_row = height_map[2] - 1 - map_row
        value = encoded[image_row * height_map[1] + column]
        assert value != grid["no_data"]
        return grid["offset"] + grid["scale"] * value

    # These cells are the second tunnel's ramp under an overlapping roof.
    # The correct support is the middle STL surface, not the roof or base.
    assert elevation_at(4.623, 7.035) == pytest.approx(0.198, abs=grid["scale"])
    assert elevation_at(4.667, 7.035) == pytest.approx(0.198, abs=grid["scale"])
    assert elevation_at(4.729, 7.047) == pytest.approx(0.209, abs=grid["scale"])


def test_rmuc2026_ground_elevation_grid_is_current_generator_output():
    generator = load_rmuc2026_elevation_generator()
    config = yaml.safe_load(RMUC2026_MAP.read_text())
    elevation_path = RMUC2026_MAP.parent / config["ground_elevation"]["grid"]["image"]
    args = SimpleNamespace(
        map_yaml=RMUC2026_MAP,
        map_pgm=RMUC2026_MAP.parent / config["image"],
        stl=RMUC2026_STL,
        world=RMUC2026_WORLD,
        max_slope=28.0,
        max_height=0.60,
        seed_tolerance=0.04,
        step_tolerance=0.005,
    )

    output, _, _, _ = generator.build(args)

    assert elevation_path.read_bytes() == output


def test_simulation_minco_uses_no_elevation_ground_connectivity():
    config = yaml.safe_load(
        (BRINGUP_DIR / "config/simulation/minco_params.yaml").read_text()
    )
    planner = config["planner_server"]["ros__parameters"]["MincoPlanner"]
    smac = planner["smac_2d"]
    ground_edge = planner["priormap"]["ground_edge_avoidance"]
    projection = planner["rog_map"]["projection"]

    assert smac["use_esdf_cost"] is False
    assert ground_edge["enable"] is False
    assert projection["prior_map"]["require_ground_support"] is False
    assert projection["observed_empty_as_free"] is True
    assert projection["bridge_observed_empty_for_ground_connectivity"] is True
    # Simulation publishes a complete organized no-return ray lattice. An
    # observed empty column with no finite occupied height must not become a
    # false downhill-hole obstacle solely because its body band is sparse.
    assert projection["min_headroom_known_ratio"] == pytest.approx(0.0)
    assert projection["near_field_prior_fill_enable"] is False
    assert projection["ground_seed_tolerance"] <= projection["max_ground_height_delta"]
    assert (
        projection["ground_connectivity_bridge_max_length"]
        < projection["ground_seed_radius"]
    )
    assert 0.0 <= projection["ground_connectivity_quantile"] < 1.0
    assert projection["ground_connectivity_quantile_lateral_radius"] > 0.0
    assert projection["ground_connectivity_quantile_min_samples"] >= 3
    assert (
        projection["ground_connectivity_fit_residual_tolerance"]
        <= projection["ground_connectivity_bridge_max_height_delta"]
    )


def test_rmuc2026_physics_supports_holonomic_ramp_contacts():
    world_root = ET.parse(RMUC2026_WORLD).getroot()
    physics = world_root.find("./world/physics[@name='default_physics']")

    assert physics is not None
    assert physics.get("default") == "1"
    assert physics.get("type") == "bullet"

    robot_root = ET.parse(SIMULATION_ROBOT_XACRO).getroot()
    for wheel_name in ("wheel_1", "wheel_2", "wheel_3", "wheel_4"):
        wheel = robot_root.find(f"./link[@name='{wheel_name}']")
        assert wheel is not None
        assert wheel.find("./collision/geometry/sphere") is not None
        assert wheel.find("./collision/geometry/cylinder") is None

    plugin = robot_root.find(
        "./gazebo/plugin[@name='rm_27_stimulation::CmdVelPoseControlSystem']"
    )
    assert plugin is not None
    assert float(plugin.findtext("stall_assist_command_threshold")) == pytest.approx(
        0.08
    )
    assert float(plugin.findtext("stall_assist_engage_velocity")) == pytest.approx(0.02)
    assert float(plugin.findtext("stall_assist_release_velocity")) == pytest.approx(
        0.10
    )
    assert float(plugin.findtext("max_stall_assist_force")) == pytest.approx(45.0)


def test_folded_upper_body_collision_fits_the_actual_cad_top():
    robot_root = ET.fromstring(subprocess.check_output(["xacro", str(SIMULATION_ROBOT_XACRO)]))
    upper = robot_root.find("./link[@name='base_link']/collision/geometry/box/../..")
    size = [float(v) for v in upper.find("./geometry/box").get("size").split()]
    center = [float(v) for v in upper.find("origin").get("xyz").split()]
    generator = load_rmuc2026_elevation_generator()
    mesh = generator._read_binary_stl(
        SIMULATION_ROBOT_XACRO.parent.parent / "meshes/rm27_sentry_visual/body.stl"
    )
    visual = next(
        visual for visual in robot_root.findall("./link[@name='base_link']/visual")
        if visual.find("./geometry/mesh").get("filename").endswith("/body.stl")
    )
    scale = [float(v) for v in visual.find("./geometry/mesh").get("scale").split()]
    vertices = mesh.reshape(-1, 3) * scale
    upper_vertices = vertices[vertices[:, 2] > 0.12]
    for axis in range(3):
        lower = center[axis] - 0.5 * size[axis]
        higher = center[axis] + 0.5 * size[axis]
        assert lower <= float(upper_vertices[:, axis].min())
        assert higher >= float(upper_vertices[:, axis].max())
        # A full-width chassis box at the folded top snags the ramp beam.
        assert higher - float(upper_vertices[:, axis].max()) <= 0.005
        assert float(upper_vertices[:, axis].min()) - lower <= 0.005

    odometry = robot_root.find(
        "./gazebo/plugin[@name='rm_27_stimulation::GroundTruthOdometrySystem']"
    )
    assert odometry is not None
    assert odometry.findtext("odom_topic") == "/ground_truth/odometry"
    assert float(odometry.findtext("odom_publish_frequency")) == 50.0
    assert robot_root.find(
        "./gazebo/plugin[@name='gz::sim::systems::OdometryPublisher']"
    ) is None


def test_simulation_collision_height_and_filter_clear_250mm_roof():
    robot = ET.fromstring(subprocess.check_output(["xacro", str(SIMULATION_ROBOT_XACRO)]))
    projection = yaml.safe_load((BRINGUP_DIR / "config/simulation/minco_params.yaml").read_text())[
        "planner_server"]["ros__parameters"]["MincoPlanner"]["rog_map"]["projection"]
    sphere = robot.find("./link[@name='wheel_1']/collision/geometry/sphere")
    axle_height = float(sphere.get("radius"))
    tops = []
    for collision in robot.findall("./link[@name='base_link']/collision"):
        origin_z = float(collision.find("origin").get("xyz").split()[2])
        box = collision.find("./geometry/box")
        half_height = (float(box.get("size").split()[2]) if box is not None else
                       float(collision.find("./geometry/cylinder").get("length"))) / 2.0
        tops.append(origin_z + half_height)
    mount = robot.find("./joint[@name='imu_joint']/origin")
    roll = float(mount.get("rpy").split()[0])
    mount_z = float(mount.get("xyz").split()[2])
    sensor = [float(v) for v in robot.find("./link[@name='imu_link']/collision/geometry/box").get("size").split()]
    tops.append(mount_z + abs(math.sin(roll)) * sensor[1] / 2.0 + abs(math.cos(roll)) * sensor[2] / 2.0)
    collision_height = axle_height + max(tops)
    assert collision_height == pytest.approx(0.240)
    assert projection["vehicle_height"] == pytest.approx(collision_height)
    assert projection["robot_origin_to_ground"] == pytest.approx(axle_height + mount_z)
    params = yaml.safe_load((BRINGUP_DIR / "config/simulation/minco_params.yaml").read_text())[
        "planner_server"]["ros__parameters"]["MincoPlanner"]
    assert params["priormap"]["static_clearance_mode"] == "polygon"
    filter_cfg = params["rog_map"]["cloud_filter"]
    filter_top = filter_cfg["positions"]["z"][0] + filter_cfg["box_sizes"]["z"][0] / 2.0
    assert filter_top >= max(tops)
    assert axle_height + filter_top + filter_cfg["box_padding"] < 0.250

@pytest.mark.parametrize("profile", ["reality", "simulation"])
def test_overlap_recovery_limits_match_controller(profile):
    config = yaml.safe_load((BRINGUP_DIR / f"config/{profile}/minco_params.yaml").read_text())
    recovery = config["planner_server"]["ros__parameters"]["MincoPlanner"]["recovery_server"]
    controller = config["controller_server"]["ros__parameters"]["MincoMpc"]
    assert controller["physical_base_frame"] == config["planner_server"]["ros__parameters"]["MincoPlanner"]["frames"]["physical_base_frame"]
    assert recovery["allow_start_overlap"]
    for quantity in ("speed", "distance", "duration"):
        assert recovery[f"overlap_max_{quantity}"] == controller[f"recovery_max_{quantity}"]
    assert controller["deadzone_speed_threshold"] < recovery["overlap_max_speed"]
    assert recovery["overlap_max_speed"] <= controller["max_planar_speed"]


def test_reality_global_seed_ignores_rolling_rog_frontier():
    config = yaml.safe_load(
        (BRINGUP_DIR / "config/reality/minco_params.yaml").read_text()
    )
    planner = config["planner_server"]["ros__parameters"]["MincoPlanner"]
    smac = planner["smac_2d"]
    ground_edge = planner["priormap"]["ground_edge_avoidance"]
    projection = planner["rog_map"]["projection"]

    assert smac["use_esdf_cost"] is False
    assert ground_edge["enable"] is False
    assert projection["prior_map"]["require_ground_support"] is False
    assert projection["observed_empty_as_free"] is True
    assert projection["bridge_observed_empty_for_ground_connectivity"] is True
    assert projection["near_field_prior_fill_enable"] is False
    assert 0.0 <= projection["ground_connectivity_quantile"] < 1.0
    assert projection["ground_connectivity_quantile_lateral_radius"] > 0.0
    assert projection["ground_connectivity_quantile_min_samples"] >= 3
    assert (
        projection["ground_connectivity_fit_residual_tolerance"]
        <= projection["ground_connectivity_bridge_max_height_delta"]
    )
    assert ground_edge["max_step"] == pytest.approx(projection["max_ground_step"])
    assert ground_edge["max_slope_deg"] == pytest.approx(
        projection["max_ground_slope_deg"]
    )
    footprint_corner_radius = math.hypot(
        0.5 * planner["safety"]["footprint_length"]
        + planner["safety"]["footprint_margin"],
        0.5 * planner["safety"]["footprint_width"]
        + planner["safety"]["footprint_margin"],
    )
    assert ground_edge["lethal_clearance_radius"] >= footprint_corner_radius + 0.05
    assert ground_edge["clearance_radius"] >= footprint_corner_radius + 0.05
    assert ground_edge["lethal_clearance_radius"] <= ground_edge["clearance_radius"]


def test_minco_rejects_missing_prior_map():
    module = load_navigation_launch()
    context = make_context("simulation", "minco", "/does/not/exist.yaml")

    with pytest.raises(RuntimeError, match="requires map"):
        module._configure_navigation_mode(context, str(BRINGUP_DIR))


@pytest.mark.parametrize(
    ("mode", "expected_package", "expected_executable"),
    [
        ("legacy", "nav2_planner", "planner_server"),
        ("minco", "minco_planner", "planner_server_mt"),
    ],
)
def test_active_minco_selects_multithreaded_planner_server(
    mode, expected_package, expected_executable
):
    module = load_navigation_launch()
    context = make_context("simulation", mode)

    execute_configuration(module, context)

    assert (
        context.launch_configurations["selected_planner_server_package"]
        == expected_package
    )
    assert (
        context.launch_configurations["selected_planner_server_executable"]
        == expected_executable
    )


def test_legacy_does_not_require_prior_map_file():
    module = load_navigation_launch()
    context = make_context("simulation", "legacy", "/does/not/exist.yaml")

    execute_configuration(module, context)

    assert context.launch_configurations["selected_navigation_params_file"] == str(
        BRINGUP_DIR / "config" / "simulation" / "nav2_params.yaml"
    )
    assert context.launch_configurations["resolved_enable_legacy_terrain"] == "true"


def test_removed_shadow_mode_is_rejected():
    module = load_navigation_launch()
    context = make_context("reality", "minco_shadow")

    with pytest.raises(RuntimeError, match="legacy, minco"):
        module._configure_navigation_mode(context, str(BRINGUP_DIR))


def test_minco_rejects_custom_legacy_params_instead_of_silently_stacking(tmp_path):
    module = load_navigation_launch()
    context = make_context("reality", "minco")
    custom = tmp_path / "custom_nav2_params.yaml"
    custom.write_text((BRINGUP_DIR / "config/reality/nav2_params.yaml").read_text())
    context.launch_configurations["params_file"] = str(custom)

    with pytest.raises(RuntimeError, match="complete single-file profile"):
        module._configure_navigation_mode(context, str(BRINGUP_DIR))


def test_minco_uses_one_complete_deployment_profile():
    module = load_navigation_launch()
    for deployment in ("reality", "simulation"):
        context = make_context(deployment, "minco")
        execute_configuration(module, context)
        path = Path(context.launch_configurations["selected_navigation_params_file"])
        assert path == BRINGUP_DIR / "config" / deployment / "minco_params.yaml"

        profile = yaml.safe_load(path.read_text())
        base = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "nav2_params.yaml").read_text()
        )
        assert "relocalization_manager" not in profile
        assert "relocalization_manager" not in base
        for node in (
            "point_lio",
            "map_server",
            "velocity_smoother",
        ):
            assert profile[node] == base[node]
        sensor = (
            "livox_ros_driver2"
            if deployment == "reality"
            else "rm27_ground_truth_localizer"
        )
        assert profile[sensor] == base[sensor]
        assert profile["controller_server"]["ros__parameters"]["progress_checker"] == (
            base["controller_server"]["ros__parameters"]["progress_checker"]
        )
        assert profile["planner_server"]["ros__parameters"]["planner_plugins"] == [
            "MincoPlanner"
        ]
        assert "FollowPath" not in profile["controller_server"]["ros__parameters"]
        assert "GridBased" not in profile["planner_server"]["ros__parameters"]
        for costmap in ("local_costmap", "global_costmap"):
            params = profile[costmap][costmap]["ros__parameters"]
            assert "intensity_voxel_layer" not in params
            assert "denoise_layer" not in params


def test_simulation_pointlio_selects_inputs_from_same_profile():
    module = load_navigation_launch()
    context = make_context("simulation", "minco")
    context.launch_configurations["use_ground_truth_odom"] = "false"
    execute_configuration(module, context)

    selected = Path(context.launch_configurations["selected_navigation_params_file"])
    planner = yaml.safe_load(selected.read_text())["planner_server"]["ros__parameters"][
        "MincoPlanner"
    ]
    point_lio = yaml.safe_load(
        (BRINGUP_DIR / "config/simulation/minco_params.yaml").read_text()
    )["minco_input_profiles"]["ros__parameters"]["point_lio"]
    assert planner["rog_map"]["projection"]["min_headroom_known_ratio"] == pytest.approx(
        point_lio["projection"]["min_headroom_known_ratio"]
    )
    assert planner["rog_map"]["projection"]["min_headroom_known_ratio"] > 0.0
    resolved = yaml.safe_load(selected.read_text())
    # Both velocity gates must use the scan-based LIO timing budget.
    assert resolved["controller_server"]["ros__parameters"]["MincoMpc"][
        "odom_timeout"
    ] == pytest.approx(point_lio["odom_timeout"])
    assert resolved["fake_vel_transform"]["ros__parameters"][
        "odom_timeout"
    ] == pytest.approx(point_lio["odom_timeout"])
    assert planner["frames"]["rog_frame"] == point_lio["frames"]["rog_frame"]
    assert planner["odom_topic"] == point_lio["odom_topic"]
    assert planner["lidar_offset_x"] == point_lio["lidar_offset_x"]
    assert planner["lidar_offset_y"] == point_lio["lidar_offset_y"]
    assert planner["rog_map"]["frame_id"] == point_lio["rog_map"]["frame_id"]
    assert planner["rog_map"]["ros_callback"]["cloud_topic"] == (
        point_lio["rog_map"]["ros_callback"]["cloud_topic"]
    )
    assert planner["rog_map"]["ros_callback"]["odom_topic"] == (
        point_lio["rog_map"]["ros_callback"]["odom_topic"]
    )
    assert planner["rog_map"]["visualization"]["frame_id"] == (
        point_lio["rog_map"]["visualization"]["frame_id"]
    )


@pytest.mark.parametrize("deployment", ["reality", "simulation"])
@pytest.mark.parametrize("mode", ["legacy", "minco"])
def test_entry_points_select_one_profile_for_every_node(monkeypatch, deployment, mode):
    path = REALITY_LAUNCH_FILE if deployment == "reality" else SIMULATION_LAUNCH_FILE
    module = load_launch(path, f"rm27_{deployment}_{mode}_entry")
    monkeypatch.setattr(
        module, "get_package_share_directory", lambda _: str(BRINGUP_DIR)
    )
    context = make_context(deployment, mode)
    context.launch_configurations["slam"] = "false"
    validator = (
        module._validate_launch_contract
        if deployment == "reality"
        else module._validate_localization_inputs
    )
    for action in validator(context):
        action.execute(context)
    suffix = "minco_params.yaml" if mode == "minco" else "nav2_params.yaml"
    assert context.launch_configurations["params_file"] == str(
        BRINGUP_DIR / "config" / deployment / suffix
    )


def test_entry_does_not_replace_explicit_custom_profile(tmp_path, monkeypatch):
    module = load_launch(REALITY_LAUNCH_FILE, "rm27_reality_custom_entry")
    monkeypatch.setattr(
        module, "get_package_share_directory", lambda _: str(BRINGUP_DIR)
    )
    context = make_context("reality", "minco")
    context.launch_configurations["slam"] = "false"
    custom = tmp_path / "nav2_params.yaml"
    custom.write_text((BRINGUP_DIR / "config/reality/minco_params.yaml").read_text())
    context.launch_configurations["params_file"] = str(custom)

    assert module._validate_launch_contract(context) == []
    assert context.launch_configurations["params_file"] == str(custom)


def test_direct_bringup_selects_minco_profile_for_localization_and_navigation(
    monkeypatch,
):
    module = load_launch(BRINGUP_LAUNCH_FILE, "rm27_direct_bringup")
    monkeypatch.setattr(
        module, "get_package_share_directory", lambda _: str(BRINGUP_DIR)
    )
    context = make_context("simulation", "minco")
    context.launch_configurations["slam"] = "false"
    for action in module._validate_launch_contract(context):
        action.execute(context)
    assert context.launch_configurations["params_file"] == str(
        BRINGUP_DIR / "config/simulation/minco_params.yaml"
    )


def test_direct_bringup_simulation_uses_sim_minco_with_default_params(monkeypatch):
    module = load_launch(BRINGUP_LAUNCH_FILE, "rm27_direct_sim_default")
    monkeypatch.setattr(
        module, "get_package_share_directory", lambda _: str(BRINGUP_DIR)
    )
    context = make_context("simulation", "minco")
    context.launch_configurations["slam"] = "false"
    context.launch_configurations["params_file"] = str(
        BRINGUP_DIR / "config/reality/nav2_params.yaml"
    )
    for action in module._validate_launch_contract(context):
        action.execute(context)
    assert context.launch_configurations["params_file"] == str(
        BRINGUP_DIR / "config/simulation/minco_params.yaml"
    )


def test_direct_navigation_reality_uses_real_minco_with_default_params():
    module = load_launch(LAUNCH_FILE, "rm27_direct_real_default")
    context = make_context("reality", "minco")
    context.launch_configurations["params_file"] = str(
        BRINGUP_DIR / "config/simulation/nav2_params.yaml"
    )
    for action in module._configure_navigation_mode(context, str(BRINGUP_DIR)):
        action.execute(context)
    assert context.launch_configurations["selected_navigation_params_file"] == str(
        BRINGUP_DIR / "config/reality/minco_params.yaml"
    )


def test_minco_profiles_keep_prior_map_placeholder():
    for deployment in ("simulation", "reality"):
        text = (BRINGUP_DIR / "config" / deployment / "minco_params.yaml").read_text()
        assert 'yaml_path: "<rog_prior_map_yaml>"' in text
        assert "enable: true" in text


def test_active_minco_profiles_expose_only_authoritative_plugins():
    for deployment in ("simulation", "reality"):
        profile = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "minco_params.yaml").read_text()
        )
        assert profile["planner_server"]["ros__parameters"]["planner_plugins"] == [
            "MincoPlanner"
        ]
        assert profile["controller_server"]["ros__parameters"][
            "controller_plugins"
        ] == ["MincoMpc"]


def test_active_minco_profiles_feed_measured_rog_obstacles_to_nav2_costmaps():
    for deployment in ("simulation", "reality"):
        profile = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "minco_params.yaml").read_text()
        )
        for costmap_name in ("local_costmap", "global_costmap"):
            params = profile[costmap_name][costmap_name]["ros__parameters"]
            assert params["plugins"] == [
                "static_layer",
                "rog_dynamic_obstacle_layer",
                "inflation_layer",
            ]
            rog_layer = params["rog_dynamic_obstacle_layer"]
            assert rog_layer["plugin"] == (
                "pb_nav2_costmap_2d::RogDynamicObstacleLayer"
            )
            assert rog_layer["topic"] == "/rog_map/dynamic_obstacles"
            assert 0 < rog_layer["obstacle_threshold"] <= 100
            assert rog_layer["stale_timeout"] > 0.0
            assert rog_layer["footprint_clearing_enabled"] is True
            expected_range = (
                2.0
                if deployment == "simulation" and costmap_name == "global_costmap"
                else 0.0
            )
            assert rog_layer["obstacle_marking_max_range"] == pytest.approx(
                expected_range
            )
            if deployment == "reality":
                inflation = params["inflation_layer"]
                assert inflation["plugin"] == "nav2_costmap_2d::InflationLayer"
                assert inflation["enabled"] is True
                assert 0.25 <= inflation["inflation_radius"] <= 1.0
                assert inflation["cost_scaling_factor"] > 0.0

        smac = profile["planner_server"]["ros__parameters"]["MincoPlanner"]["smac_2d"]
        expected_cost_penalty = 2.0 if deployment == "simulation" else 8.0
        assert smac["cost_penalty"] == pytest.approx(expected_cost_penalty)
        assert smac["use_quadratic_cost_penalty"] is False
        dynamic_global = profile["planner_server"]["ros__parameters"]["MincoPlanner"][
            "priormap"
        ]["dynamic_global_obstacle"]
        assert dynamic_global["enable"] is (deployment == "reality")
        local_path = profile["planner_server"]["ros__parameters"]["MincoPlanner"][
            "local_path"
        ]
        assert local_path["shortcut_peak_cost_slack"] == pytest.approx(10.0)
        assert local_path["shortcut_mean_cost_slack"] == pytest.approx(5.0)
        assert 0.0 < local_path["observed_prefix_max_velocity"]
        assert (
            local_path["observed_prefix_max_velocity"]
            < profile["planner_server"]["ros__parameters"]["MincoPlanner"][
                "minco_optimizer"
            ]["max_velocity"]
        )


def test_active_minco_profiles_keep_physical_pose_and_bounded_reference_contracts():
    for deployment in ("simulation", "reality"):
        profile = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "minco_params.yaml").read_text()
        )
        legacy = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "nav2_params.yaml").read_text()
        )
        planner = profile["planner_server"]["ros__parameters"]["MincoPlanner"]
        controller = profile["controller_server"]["ros__parameters"]["MincoMpc"]
        nav2_goal_tolerance = legacy["controller_server"]["ros__parameters"][
            "general_goal_checker"
        ]["xy_goal_tolerance"]

        assert planner["frames"]["physical_base_frame"] == "base_link"
        assert planner["rog_map"]["cloud_filter"]["filter_mode"] == "transform_cloud"
        assert 0.0 < controller["reference_progress_max_lead_time"] <= 0.5
        assert (
            controller["reference_progress_max_lead_time"]
            <= controller["reference_startup_max_lead_time"]
        )
        assert (
            controller["reference_startup_max_lead_time"]
            + controller["lookahead_time"]
            <= planner["safety"]["check_horizon"]
        )
        assert (
            controller["deadzone_speed_threshold"]
            < controller["reference_startup_target_speed"]
            <= planner["local_path"]["observed_prefix_max_velocity"]
        )
        assert (
            controller["deadzone_speed_threshold"]
            < controller["reference_startup_min_command_speed"]
            <= controller["max_planar_speed"]
        )
        assert 0.0 < planner["minco_optimizer"]["successful_replan_period"] <= 0.5
        assert planner["minco_optimizer"]["enable_yaw_opt"] is True
        assert (
            0.0
            <= controller["slope_slowdown_start_angle"]
            < controller["slope_full_slowdown_angle"]
        )
        assert 0.0 < controller["slope_speed_limit"] <= controller["max_planar_speed"]
        assert (
            0.0
            < planner["minco_optimizer"]["traj_goal_tolerance"]
            < nav2_goal_tolerance
        )

    reality = yaml.safe_load(
        (BRINGUP_DIR / "config" / "reality" / "minco_params.yaml").read_text()
    )
    real_controller = reality["controller_server"]["ros__parameters"]
    assert real_controller["progress_checker"]["required_movement_radius"] <= 0.10
    assert real_controller["progress_checker"]["movement_time_allowance"] >= 15.0


def test_reality_short_ramp_speed_and_connectivity_contract():
    reality = yaml.safe_load(
        (BRINGUP_DIR / "config/reality/minco_params.yaml").read_text()
    )
    planner = reality["planner_server"]["ros__parameters"]["MincoPlanner"]
    controller = reality["controller_server"]["ros__parameters"]["MincoMpc"]
    projection = planner["rog_map"]["projection"]

    assert controller["reference_startup_min_command_speed"] == pytest.approx(
        planner["local_path"]["observed_prefix_max_velocity"]
    )
    assert controller["uphill_startup_min_grade"] == pytest.approx(0.03)
    assert controller["uphill_full_assist_grade"] == pytest.approx(0.18)
    assert controller["uphill_assist_min_reference_speed"] > planner["local_path"][
        "observed_prefix_max_velocity"
    ]
    assert controller["uphill_startup_min_command_speed"] == pytest.approx(0.90)
    assert reality["controller_server"]["ros__parameters"]["progress_checker"][
        "required_movement_radius"
    ] == pytest.approx(0.05)
    assert projection["ground_connectivity_bridge_max_length"] == pytest.approx(0.60)


def test_simulation_minco_gate_clearance_accounts_for_voxel_quantization():
    simulation = yaml.safe_load(
        (BRINGUP_DIR / "config/simulation/minco_params.yaml").read_text()
    )
    reality = yaml.safe_load(
        (BRINGUP_DIR / "config/reality/minco_params.yaml").read_text()
    )
    simulation_projection = simulation["planner_server"]["ros__parameters"][
        "MincoPlanner"
    ]["rog_map"]["projection"]
    reality_projection = reality["planner_server"]["ros__parameters"][
        "MincoPlanner"
    ]["rog_map"]["projection"]

    # The folded simulation vehicle is 240 mm tall; its 250 mm target gate
    # must retain positive clearance without borrowing the old 165 mm chassis.
    assert simulation_projection["vehicle_height"] == pytest.approx(0.24)
    assert simulation_projection["headroom_margin"] == pytest.approx(0.0)
    assert simulation_projection["headroom_voxel_inset_fraction"] == pytest.approx(
        0.0
    )
    assert (
        simulation_projection["vehicle_height"]
        + simulation_projection["headroom_margin"]
        < 0.250
    )

    # The simulator's deterministic quantization budget must not weaken the
    # independently calibrated hardware clearance policy.
    assert reality_projection["headroom_margin"] > 0.0
    assert reality_projection["min_headroom_known_ratio"] > simulation_projection[
        "min_headroom_known_ratio"
    ]
    assert (
        reality_projection["headroom_voxel_inset_fraction"]
        > simulation_projection["headroom_voxel_inset_fraction"]
    )


def test_simulated_no_return_rays_match_embedded_rog_range_and_resolution():
    simulation_nav = yaml.safe_load(
        (BRINGUP_DIR / "config" / "simulation" / "nav2_params.yaml").read_text()
    )
    simulation_minco = yaml.safe_load(
        (BRINGUP_DIR / "config" / "simulation" / "minco_params.yaml").read_text()
    )
    localizer = simulation_nav["rm27_ground_truth_localizer"]["ros__parameters"]
    rog = simulation_minco["planner_server"]["ros__parameters"]["MincoPlanner"][
        "rog_map"
    ]

    assert localizer["reconstruct_no_return_rays"] is True
    assert localizer["lidar_horizontal_samples"] == 360
    lidar = ET.parse(SIMULATION_ROBOT_XACRO.parent / "mid360.xacro")
    vertical_samples = int(lidar.findtext(".//scan/vertical/samples"))
    assert localizer["lidar_vertical_samples"] == vertical_samples
    assert simulation_minco["rm27_ground_truth_localizer"]["ros__parameters"][
        "lidar_vertical_samples"
    ] == vertical_samples
    # A <=128 px Ogre2 cubemap cannot resolve the 10 mm tunnel clearance.
    assert vertical_samples > 128
    assert localizer["rog_raycast_max_range"] == rog["raycasting"]["ray_range"][1]
    assert localizer["rog_map_resolution"] == rog["resolution"]
    assert localizer["no_return_ray_length"] >= (
        localizer["rog_raycast_max_range"] + 2.0 * localizer["rog_map_resolution"]
    )
    assert localizer["no_return_horizontal_stride"] == 1
    assert localizer["no_return_vertical_stride"] == 1
    assert localizer["cycle_no_return_stride_phase"] is False
    assert rog["map_size"] == [6.0, 6.0, 2.0]
    assert rog["esdf"]["local_update_box"] == rog["map_size"]
    assert rog["raycasting"]["local_update_box"] == rog["map_size"]

    reality_nav = yaml.safe_load(
        (BRINGUP_DIR / "config" / "reality" / "nav2_params.yaml").read_text()
    )
    assert "rm27_ground_truth_localizer" not in reality_nav


def test_simulation_minco_speed_limit_is_faster_but_stays_inside_mpc_envelope():
    simulation = yaml.safe_load(
        (BRINGUP_DIR / "config" / "simulation" / "minco_params.yaml").read_text()
    )
    reality = yaml.safe_load(
        (BRINGUP_DIR / "config" / "reality" / "minco_params.yaml").read_text()
    )

    sim_planner = simulation["planner_server"]["ros__parameters"]["MincoPlanner"]
    sim_optimizer = sim_planner["minco_optimizer"]
    sim_mpc = simulation["controller_server"]["ros__parameters"]["MincoMpc"]
    real_mpc = reality["controller_server"]["ros__parameters"]["MincoMpc"]

    assert sim_optimizer["max_velocity"] == pytest.approx(1.5)
    assert sim_mpc["max_planar_speed"] > real_mpc["max_planar_speed"]
    assert sim_optimizer["terminal_velocity_ratio"] == pytest.approx(0.85)
    assert 0.0 < sim_optimizer["terminal_velocity_ratio"] < 1.0
    assert sim_optimizer["max_trajectory_duration"] == pytest.approx(20.0)
    assert sim_optimizer["max_velocity"] <= sim_mpc["vx_max"]
    assert sim_optimizer["max_velocity"] <= sim_mpc["vy_max"]
    assert sim_optimizer["max_velocity"] == pytest.approx(sim_mpc["max_planar_speed"])
    assert sim_mpc["slope_speed_limit"] < sim_mpc["max_planar_speed"]
    assert sim_mpc["uphill_startup_min_command_speed"] <= sim_mpc["slope_speed_limit"]
    assert sim_mpc["uphill_startup_min_grade"] < sim_mpc["uphill_full_assist_grade"]
    assert sim_optimizer["max_acceleration"] <= sim_mpc["ax_max"]
    assert sim_optimizer["max_acceleration"] <= sim_mpc["ay_max"]
    safety = sim_planner["safety"]
    assert (
        safety["collision_cache_reuse_max_duration"]
        < safety["optimizer_failure_cache_reuse_max_duration"]
        <= safety["check_horizon"]
    )

    brake_distance = sim_optimizer["max_velocity"] ** 2 / (
        2.0 * sim_optimizer["max_acceleration"]
    )
    assert brake_distance < sim_optimizer["lookahead_dist"]
    sim_projection = sim_planner["rog_map"]["projection"]
    hard_footprint_length = (
        sim_planner["safety"]["footprint_length"]
        + 2.0 * sim_planner["safety"]["footprint_margin"]
    )
    required_forward_reach = 0.5 * hard_footprint_length + brake_distance
    assert 0.5 * min(sim_planner["rog_map"]["map_size"][:2]) >= required_forward_reach
    if sim_projection["near_field_prior_fill_enable"]:
        assert (
            0.5 * sim_projection["near_field_prior_fill_length"]
            >= required_forward_reach - 0.05
        )
    assert (
        sim_planner["safety"]["map_timeout"]
        < sim_planner["rog_map"]["decay"]["keep_time"]
    )
    assert sim_planner["safety"]["map_timeout"] == pytest.approx(2.50)
    assert (
        0.0
        < sim_projection["clearance_dropout_hold_time"]
        < sim_planner["rog_map"]["decay"]["keep_time"]
    )
    assert sim_projection["clearance_hole_fill_enable"] is True
    assert sim_projection["clearance_hole_fill_max_width"] <= hard_footprint_length


def test_active_footprint_bootstrap_covers_one_rog_seed_step():
    simulation = yaml.safe_load(
        (BRINGUP_DIR / "config" / "simulation" / "minco_params.yaml").read_text()
    )
    reality = yaml.safe_load(
        (BRINGUP_DIR / "config" / "reality" / "minco_params.yaml").read_text()
    )
    for profile in (simulation, reality):
        planner = profile["planner_server"]["ros__parameters"]["MincoPlanner"]
        projection = planner["rog_map"]["projection"]
        safety = planner["safety"]
        seed_step = planner["priormap"]["rog_boundary_sample_step"]

        required_length = (
            safety["footprint_length"]
            + 2.0 * safety["footprint_margin"]
            + 2.0 * seed_step
        )
        required_width = (
            safety["footprint_width"]
            + 2.0 * safety["footprint_margin"]
            + 2.0 * seed_step
        )
        assert projection["robot_footprint_clear_length"] == pytest.approx(
            required_length
        )
        assert projection["robot_footprint_clear_width"] == pytest.approx(
            required_width
        )


def test_reality_observation_bootstrap_is_holonomic_and_can_stop_inside_envelope():
    reality = yaml.safe_load(
        (BRINGUP_DIR / "config" / "reality" / "minco_params.yaml").read_text()
    )
    planner = reality["planner_server"]["ros__parameters"]["MincoPlanner"]
    projection = planner["rog_map"]["projection"]
    safety = planner["safety"]
    optimizer = planner["minco_optimizer"]
    bootstrap_speed = planner["local_path"]["observed_prefix_max_velocity"]
    brake_distance = bootstrap_speed**2 / (2.0 * optimizer["max_acceleration"])
    raster_guard = planner["rog_map"]["resolution"]

    assert projection["near_field_prior_fill_length"] == pytest.approx(
        projection["near_field_prior_fill_width"]
    )
    for dimension in ("length", "width"):
        hard_footprint = (
            safety[f"footprint_{dimension}"] + 2.0 * safety["footprint_margin"]
        )
        required_half_reach = 0.5 * hard_footprint + brake_distance + raster_guard
        assert (
            0.5 * projection[f"near_field_prior_fill_{dimension}"]
            >= required_half_reach - 1.0e-9
        )


def test_active_minco_profiles_disable_unsafe_motion_entry_points():
    for deployment in ("simulation", "reality"):
        profile = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "minco_params.yaml").read_text()
        )
        assert profile["bt_navigator"]["ros__parameters"]["navigators"] == [
            "navigate_to_pose"
        ]
        assert profile["behavior_server"]["ros__parameters"]["behavior_plugins"] == [
            "wait"
        ]
        assert (
            profile["fake_vel_transform"]["ros__parameters"]["enable_cmd_spin"] is False
        )
        assert (
            profile["fake_vel_transform"]["ros__parameters"]["terrain_guard_enabled"]
            is False
        )

        legacy = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "nav2_params.yaml").read_text()
        )
        assert legacy["bt_navigator"]["ros__parameters"]["navigators"] == [
            "navigate_to_pose",
            "navigate_through_poses",
        ]
        assert set(
            legacy["behavior_server"]["ros__parameters"]["behavior_plugins"]
        ) >= {"spin", "backup", "drive_on_heading", "assisted_teleop", "wait"}
        assert (
            legacy["fake_vel_transform"]["ros__parameters"]["terrain_guard_enabled"]
            is True
        )


def test_legacy_costmaps_fail_stale_terrain_inputs_closed():
    expected_timeouts = {"simulation": 1.5, "reality": 0.5}
    for deployment, timeout in expected_timeouts.items():
        legacy = yaml.safe_load(
            (BRINGUP_DIR / "config" / deployment / "nav2_params.yaml").read_text()
        )
        local_source = legacy["local_costmap"]["local_costmap"]["ros__parameters"][
            "intensity_voxel_layer"
        ]["terrain_map"]
        global_source = legacy["global_costmap"]["global_costmap"]["ros__parameters"][
            "intensity_voxel_layer"
        ]["terrain_map_ext"]
        guard = legacy["fake_vel_transform"]["ros__parameters"]

        assert local_source["expected_update_rate"] == pytest.approx(timeout)
        assert global_source["expected_update_rate"] == pytest.approx(timeout)
        assert guard["terrain_timeout"] == pytest.approx(timeout)
        assert guard["terrain_map_topic"] == "terrain_map"


def test_navigation_nodes_load_only_one_parameter_file():
    launch_text = LAUNCH_FILE.read_text()
    assert "navigation_parameters = [configured_params]" in launch_text
    assert "minco_shadow" not in launch_text
    assert "configured_minco_params" not in launch_text


def test_legacy_terrain_consumers_use_sensor_data_qos():
    terrain_sources = (
        SOURCE_DIR / "pnx-perception" / "terrain_analysis" / "src" / "terrainAnalysis.cpp",
        SOURCE_DIR / "pnx-perception" / "terrain_analysis_ext" / "src" / "terrainAnalysisExt.cpp",
    )
    for source in terrain_sources:
        text = source.read_text()
        assert '"registered_scan", rclcpp::SensorDataQoS().keep_last(1)' in text


def test_rviz_keeps_heavy_scan_optional_and_minco_outputs_visible():
    rviz = yaml.safe_load((BRINGUP_DIR / "rviz" / "nav2_default_view.rviz").read_text())
    displays = rviz["Visualization Manager"]["Displays"]
    rog_group = next(
        display for display in displays if display.get("Name") == "ROG Map"
    )
    registered = next(
        display
        for display in rog_group["Displays"]
        if display.get("Name") == "Registered Scan"
    )
    minco_path = next(
        display
        for display in rog_group["Displays"]
        if display.get("Name") == "MINCO Optimized Path"
    )
    occupied = next(
        display
        for display in rog_group["Displays"]
        if display.get("Name") == "Occupied Voxels"
    )
    dynamic_obstacles = next(
        display
        for display in rog_group["Displays"]
        if display.get("Name") == "ROG Raw Input (Before Inflation)"
    )
    global_planner_group = next(
        display for display in displays if display.get("Name") == "Global Planner"
    )
    inflated_costs = next(
        display
        for display in global_planner_group["Displays"]
        if display.get("Name") == "Final Inflation + Obstacle Cores (Point Cloud)"
    )
    dynamic_inflation = next(
        display
        for display in global_planner_group["Displays"]
        if display.get("Name") == "Dynamic Inflation (Final Costmap)"
    )

    assert registered["Enabled"] is False
    assert registered["Value"] is False
    assert registered["Topic"]["Reliability Policy"] == "Best Effort"
    assert registered["Topic"]["Value"] == "/registered_scan"
    assert occupied["Enabled"] is True
    assert occupied["Topic"]["Value"] == "/rog_map/occupied"
    assert dynamic_obstacles["Enabled"] is True
    assert dynamic_obstacles["Draw Behind"] is True
    assert dynamic_obstacles["Alpha"] < 0.5
    assert dynamic_obstacles["Topic"]["Value"] == "/rog_map/dynamic_obstacles"
    assert dynamic_obstacles["Topic"]["Reliability Policy"] == "Best Effort"
    assert inflated_costs["Enabled"] is True
    assert inflated_costs["Style"] == "Flat Squares"
    assert inflated_costs["Max Intensity"] == pytest.approx(254)
    assert inflated_costs["Topic"]["Value"] == "/minco/global_costmap_soft_costs"
    assert inflated_costs["Topic"]["Durability Policy"] == "Transient Local"
    assert dynamic_inflation["Enabled"] is True
    assert dynamic_inflation["Topic"]["Value"] == "/minco/dynamic_costmap_inflation"
    assert dynamic_inflation["Topic"]["Durability Policy"] == "Transient Local"
    assert minco_path["Topic"]["Value"] == "/opt_path_vis"


def test_minco_multi_goal_paths_are_not_silently_mirrored_or_executed():
    active_tree = (
        BRINGUP_DIR / "behavior_trees" / "navigate_through_poses_w_minco_replanning.xml"
    ).read_text()
    assert "<AlwaysFailure" in active_tree
    assert "ComputePathThroughPoses" not in active_tree


def test_reality_entry_rejects_slam_with_minco_before_starting_drivers():
    module = load_launch(REALITY_LAUNCH_FILE, "rm27_reality_launch")
    context = LaunchContext()
    context.launch_configurations.update(
        {"namespace": "", "slam": "true", "navigation_mode": "minco"}
    )

    with pytest.raises(RuntimeError, match="supports navigation_mode:=legacy only"):
        module._validate_launch_contract(context)


def test_simulation_entry_rejects_slam_with_minco_before_starting_localization():
    module = load_launch(SIMULATION_LAUNCH_FILE, "rm27_simulation_launch")
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "namespace": "",
            "slam": "true",
            "navigation_mode": "minco",
            "use_ground_truth_odom": "false",
            "prior_pcd_file": "/does/not/matter.pcd",
            "world": "test",
        }
    )

    with pytest.raises(RuntimeError, match="supports navigation_mode:=legacy only"):
        module._validate_localization_inputs(context)


def test_simulation_entry_rejects_nonempty_namespace_before_starting_localization():
    module = load_launch(SIMULATION_LAUNCH_FILE, "rm27_simulation_namespace_launch")
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "namespace": "robot1",
            "slam": "false",
            "navigation_mode": "legacy",
            "use_ground_truth_odom": "true",
            "prior_pcd_file": "/does/not/matter.pcd",
            "world": "test",
        }
    )

    with pytest.raises(RuntimeError, match="Non-empty namespace") as error:
        module._validate_localization_inputs(context)
    assert "Omit the namespace argument" in str(error.value)


@pytest.mark.parametrize("world,expected", [
    ("RMUC2027", "RMUC2027.pcd"), ("RMUL2027", "RMUL2027.pcd"),
    ("tunnel_ramp_test", "tunnel_ramp_test.pcd"),
])
def test_simulation_prior_uses_the_current_world_geometry(world, expected):
    module = load_launch(SIMULATION_LAUNCH_FILE, "rm27_prior_selection")
    context = LaunchContext()
    context.launch_configurations["world"] = world
    argument = next(action for action in module.generate_launch_description().entities
                    if isinstance(action, DeclareLaunchArgument) and action.name == "prior_pcd_file")
    assert Path(perform_substitutions(context, argument.default_value)).name == expected
    # A supplied prior remains an explicit override of the world default.
    context.launch_configurations["prior_pcd_file"] = "/tmp/custom.pcd"
    argument.execute(context)
    assert context.launch_configurations["prior_pcd_file"] == "/tmp/custom.pcd"


@pytest.mark.parametrize("filename", ["nav2_params.yaml", "minco_params.yaml"])
def test_rmuc2027_prior_is_not_translated_twice(filename):
    module = load_launch(SIMULATION_LAUNCH_FILE, "rm27_prior_coordinates")
    source = BRINGUP_DIR / "config/simulation" / filename
    resolved = Path(module._apply_world_profile(str(source), "RMUC2027"))
    try:
        original = yaml.safe_load(source.read_text())
        data = yaml.safe_load(resolved.read_text())
        params = data["rm27_backend"]["ros__parameters"]
        assert params["prior_map.transform"] == [0.0] * 6
        assert "relocalization_manager" not in original
        assert "relocalization_manager" not in data
        for gate in [
            "prior_map.max_rmse", "prior_map.min_inlier_ratio", "prior_map.min_inliers",
            "prior_map.rmse_failures_before_suspect",
            "recovery.allow_unbounded_auto_recovery",
        ]:
            assert params[gate] == original["rm27_backend"]["ros__parameters"][gate]
        assert data["point_lio"] == original["point_lio"]
    finally:
        resolved.unlink()


def test_rmuc2027_export_identity_density_and_provenance():
    directory = BRINGUP_DIR / "pcd/simulation"
    pcd = directory / "RMUC2027.pcd"
    metadata = json.loads((directory / "RMUC2027_manifest.json").read_text())
    assert 5_800_000 <= pcd.stat().st_size < 6_200_000
    assert hashlib.sha256(pcd.read_bytes()).hexdigest() == metadata["map_sha256"]
    assert metadata["source_type"] == "gazebo_RM27_world_visible_surface_prior"
    assert metadata["frame_id"] == "map" and metadata["units"] == "metres"
    assert metadata["prior_pcd_transform"] == [0.0] * 6
    assert metadata["T_map_world"] == [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
    assert metadata["pcd_points"] > 450_000
    for path, expected in metadata["source_asset_sha256"].items():
        assert hashlib.sha256((BRINGUP_DIR.parents[2] / path).read_bytes()).hexdigest() == expected, path


def test_tunnel_ramp_collision_surface_and_support_yaml_are_continuous():
    sdf_root = ET.parse(TUNNEL_RAMP_WORLD).getroot()
    world = sdf_root.find("world")
    assert world is not None

    ramp_pose, ramp_size = _sdf_box(world, "short_ramp")
    platform_pose, platform_size = _sdf_box(world, "ramp_platform")
    ramp_x, ramp_y, ramp_z, ramp_roll, ramp_pitch, ramp_yaw = ramp_pose
    ramp_length, ramp_width, ramp_thickness = ramp_size
    platform_x, platform_y, platform_z, platform_roll, platform_pitch, platform_yaw = (
        platform_pose
    )
    platform_length, platform_width, platform_thickness = platform_size

    assert (ramp_roll, ramp_yaw) == pytest.approx((0.0, 0.0), abs=1.0e-12)
    assert (platform_roll, platform_pitch, platform_yaw) == pytest.approx(
        (0.0, 0.0, 0.0), abs=1.0e-12
    )
    assert ramp_pitch < 0.0

    def ramp_top_endpoint(local_x):
        local_z = 0.5 * ramp_thickness
        return (
            ramp_x + math.cos(ramp_pitch) * local_x + math.sin(ramp_pitch) * local_z,
            ramp_z - math.sin(ramp_pitch) * local_x + math.cos(ramp_pitch) * local_z,
        )

    ramp_start = ramp_top_endpoint(-0.5 * ramp_length)
    ramp_end = ramp_top_endpoint(0.5 * ramp_length)
    platform_start_x = platform_x - 0.5 * platform_length
    platform_end_x = platform_x + 0.5 * platform_length
    platform_top_z = platform_z + 0.5 * platform_thickness

    height_tolerance = 1.0e-3
    edge_tolerance = 1.0e-3
    assert ramp_start[1] == pytest.approx(0.0, abs=height_tolerance)
    assert ramp_end[1] == pytest.approx(platform_top_z, abs=height_tolerance)
    assert 0.0 <= platform_start_x - ramp_end[0] <= edge_tolerance

    map_config = yaml.safe_load(TUNNEL_RAMP_MAP.read_text())
    elevation = map_config["ground_elevation"]
    patches = {patch["name"]: patch for patch in elevation["patches"]}
    ramp_support = patches["ramp"]
    platform_support = patches["platform"]
    ramp_bounds = ramp_support["bounds"]
    platform_bounds = platform_support["bounds"]

    assert elevation["default_height"] == pytest.approx(0.0, abs=height_tolerance)
    assert ramp_bounds == pytest.approx(
        [
            ramp_start[0],
            ramp_y - 0.5 * ramp_width,
            ramp_end[0],
            ramp_y + 0.5 * ramp_width,
        ],
        abs=height_tolerance,
    )
    assert platform_bounds == pytest.approx(
        [
            platform_start_x,
            platform_y - 0.5 * platform_width,
            platform_end_x,
            platform_y + 0.5 * platform_width,
        ],
        abs=height_tolerance,
    )

    geometric_slope = (ramp_end[1] - ramp_start[1]) / (ramp_end[0] - ramp_start[0])
    assert ramp_support["slope"] == pytest.approx([geometric_slope, 0.0], abs=5.0e-4)
    assert _support_height(ramp_support, ramp_bounds[0]) == pytest.approx(
        ramp_start[1], abs=height_tolerance
    )
    assert _support_height(ramp_support, ramp_bounds[2]) == pytest.approx(
        ramp_end[1], abs=height_tolerance
    )
    assert _support_height(platform_support, platform_bounds[0]) == pytest.approx(
        platform_top_z, abs=height_tolerance
    )
    assert _support_height(ramp_support, ramp_bounds[2]) == pytest.approx(
        _support_height(platform_support, platform_bounds[0]),
        abs=height_tolerance,
    )
    assert 0.0 <= platform_bounds[0] - ramp_bounds[2] <= edge_tolerance
    assert platform_bounds[0] - ramp_bounds[2] == pytest.approx(
        platform_start_x - ramp_end[0], abs=height_tolerance
    )


LOCALIZATION_LAUNCH_FILE = BRINGUP_DIR / "launch" / "localization_launch.py"


def _bringup_contract(monkeypatch, **overrides):
    module = load_launch(BRINGUP_LAUNCH_FILE, "rm27_bringup_localization_mode")
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(BRINGUP_DIR))
    context = make_context("simulation", "minco")
    context.launch_configurations.update({"slam": "false", **overrides})
    return module._validate_launch_contract(context)


def test_bringup_validates_localization_mode(monkeypatch):
    _bringup_contract(monkeypatch, use_ground_truth_odom="false", localization_mode="loop")
    _bringup_contract(monkeypatch, use_ground_truth_odom="false", localization_mode="odometry")
    _bringup_contract(monkeypatch, use_ground_truth_odom="false")  # 未声明时为 auto
    _bringup_contract(monkeypatch, use_ground_truth_odom="true", localization_mode="auto")  # GT 不启动后端，auto 不冲突
    with pytest.raises(RuntimeError, match="prior_map, loop, odometry"):
        _bringup_contract(monkeypatch, use_ground_truth_odom="false", localization_mode="invalid_mode")
    with pytest.raises(RuntimeError, match="mutually exclusive"):
        _bringup_contract(monkeypatch, use_ground_truth_odom="true", localization_mode="loop")
    with pytest.raises(RuntimeError, match="mutually exclusive"):
        _bringup_contract(monkeypatch, use_ground_truth_odom="true", localization_mode="odometry")


def _backend_parameters(monkeypatch, params_file, mode):
    from launch.actions import OpaqueFunction

    module = load_launch(LOCALIZATION_LAUNCH_FILE, f"rm27_localization_{mode}")
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(BRINGUP_DIR))
    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update({
        "namespace": "", "map": "/tmp/m.yaml", "prior_pcd_file": "/tmp/p.pcd", "use_sim_time": "true",
        "params_file": str(params_file), "use_ground_truth_odom": "false", "localization_mode": mode,
        "log_level": "info", "use_composition": "false", "use_respawn": "false", "autostart": "true",
        "container_name": "nav2_container"})
    backend = [e for e in description.entities if isinstance(e, OpaqueFunction)][-1]
    from launch_ros.actions import Node

    nodes = [e for e in backend.execute(context) if isinstance(e, Node)]
    assert len(nodes) == 1
    raw = [p for p in getattr(nodes[0], "_Node__parameters") if isinstance(p, dict)][-1]
    # launch_ros 把键值规范化为替换元组；在同一上下文求值后再断言。
    value = lambda v: yaml.safe_load(perform_substitutions(context, list(v))) if isinstance(v, tuple) else v
    return {perform_substitutions(context, list(k)): value(v) for k, v in raw.items()}


def test_localization_launch_routes_loop_mode_with_world_startup_pose(monkeypatch, tmp_path):
    simulation = load_launch(SIMULATION_LAUNCH_FILE, "rm27_sim_profile_for_loop")
    resolved = simulation._apply_world_profile(
        str(BRINGUP_DIR / "config/simulation/minco_params.yaml"), "RMUC2027")
    loop = _backend_parameters(monkeypatch, resolved, "loop")
    assert loop["constraint.mode"] == "loop" and loop["output.publish_tf"] is True
    assert "recovery.navigation_grid" not in loop  # 回环模式只用地图包背景，不因改栅格失效
    prior = _backend_parameters(monkeypatch, resolved, "prior_map")
    assert prior["constraint.mode"] == "prior_map" and "recovery.navigation_grid" in prior


def test_localization_launch_rejects_loop_without_startup_pose(monkeypatch):
    with pytest.raises(ValueError, match="startup_pose.enabled=true"):
        _backend_parameters(monkeypatch, BRINGUP_DIR / "config/reality/minco_params.yaml", "loop")


@pytest.mark.parametrize(
    "filename,expected_mode",
    [("nav2_params.yaml", "prior_map"), ("minco_params.yaml", "odometry")],
)
def test_reality_profiles_resolve_backend_with_tf_in_auto_mode(
    monkeypatch, filename, expected_mode
):
    resolved = _backend_parameters(
        monkeypatch, BRINGUP_DIR / "config" / "reality" / filename, "auto"
    )
    assert resolved["constraint.mode"] == expected_mode
    assert resolved["output.publish_tf"] is True
    if expected_mode == "prior_map":
        assert "recovery.navigation_grid" in resolved
    else:
        assert "recovery.navigation_grid" not in resolved


def test_localization_launch_auto_mode_follows_params_yaml(monkeypatch, tmp_path):
    simulation = load_launch(SIMULATION_LAUNCH_FILE, "rm27_sim_profile_for_auto")
    resolved = Path(simulation._apply_world_profile(
        str(BRINGUP_DIR / "config/simulation/minco_params.yaml"), "RMUC2027"))
    configuration = yaml.safe_load(resolved.read_text())
    for mode in ("loop", "prior_map", "odometry"):
        configuration["rm27_backend"]["ros__parameters"]["constraint.mode"] = mode
        path = tmp_path / f"{mode}.yaml"
        path.write_text(yaml.safe_dump(configuration))
        auto_params = _backend_parameters(monkeypatch, path, "auto")
        assert auto_params["constraint.mode"] == mode
        assert auto_params["output.publish_tf"] is True
        # 显式启动参数仍优先于 YAML。
        other = "prior_map" if mode != "prior_map" else "odometry"
        assert _backend_parameters(monkeypatch, path, other)["constraint.mode"] == other
    configuration["rm27_backend"]["ros__parameters"]["constraint.mode"] = "invalid_mode"
    path = tmp_path / "invalid.yaml"
    path.write_text(yaml.safe_dump(configuration))
    with pytest.raises(ValueError, match="prior_map, loop, or odometry"):
        _backend_parameters(monkeypatch, path, "auto")
