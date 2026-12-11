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


import os

from launch_bringup_logging.session import console_color, save_parameters
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, SetEnvironmentVariable, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("launch_bringup")

    namespace = LaunchConfiguration("namespace")
    map_yaml_file = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    params_file = LaunchConfiguration("params_file")
    use_composition = LaunchConfiguration("use_composition")
    container_name = LaunchConfiguration("container_name")
    container_name_full = (namespace, "/", container_name)
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    use_ground_truth_odom = LaunchConfiguration("use_ground_truth_odom")
    localization_mode = LaunchConfiguration("localization_mode", default="auto")

    run_gicp = UnlessCondition(use_ground_truth_odom)
    lifecycle_nodes = ["map_server"]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", console_color())

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace. Keep empty for the current single-robot setup.",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map", description="Full path to map yaml file to load"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value="",
        description="Full path to prior PCD file to load",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="False",
        description="Use composed bringup if True",
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        "container_name",
        default_value="nav2_container",
        description="the name of container that nodes will load in if use composition",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    declare_use_ground_truth_odom_cmd = DeclareLaunchArgument(
        "use_ground_truth_odom",
        default_value="False",
        description="Use simulation ground-truth localization instead of Point-LIO and GICP",
    )

    declare_localization_mode_cmd = DeclareLaunchArgument(
        "localization_mode",
        default_value="auto",
        description="Backend global constraint for Point-LIO navigation: auto (use "
        "rm27_backend constraint.mode from params_file), prior_map, loop, or odometry",
    )

    start_point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="point_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[
            configured_params,
            {"prior_pcd.prior_pcd_map_path": prior_pcd_file},
        ],
        arguments=["--ros-args", "--log-level", log_level],
        condition=UnlessCondition(use_ground_truth_odom),
    )

    load_nodes = GroupAction(
        condition=UnlessCondition(use_composition),
        actions=[
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                arguments=["--ros-args", "--log-level", log_level],
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": lifecycle_nodes},
                ],
            ),
        ],
    )

    load_composable_nodes = LoadComposableNodes(
        condition=IfCondition(use_composition),
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package="nav2_map_server",
                plugin="nav2_map_server::MapServer",
                name="map_server",
                parameters=[configured_params],
            ),
            ComposableNode(
                package="nav2_lifecycle_manager",
                plugin="nav2_lifecycle_manager::LifecycleManager",
                name="lifecycle_manager_localization",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": autostart,
                        "node_names": lifecycle_nodes,
                    }
                ],
            ),
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_use_ground_truth_odom_cmd)
    ld.add_action(declare_localization_mode_cmd)

    # Add the actions to launch all of the localiztion nodes
    ld.add_action(start_point_lio_node)
    # 后端链接重定位计算库，同一进程内调度，禁止第二个 TF 发布者。
    def start_backend(context):
        save_parameters(context, "localization", configured_params)
        with open(params_file.perform(context), encoding="utf-8") as stream:
            configuration = yaml.safe_load(stream) or {}
        enabled = configuration.get("rm27_backend", {}).get("ros__parameters", {}).get("enabled", False)
        if not isinstance(enabled, bool):
            raise ValueError("rm27_backend.enabled must be a YAML boolean")
        if LaunchConfiguration("use_ground_truth_odom").perform(context).lower() in {"true", "1"}:
            return []
        if not enabled:
            raise ValueError("Point-LIO navigation requires rm27_backend.enabled=true")
        backend = configuration.get("rm27_backend", {}).get("ros__parameters", {})
        mode = localization_mode.perform(context).strip().lower()
        source = "launch argument localization_mode"
        if mode == "auto":
            # 未显式传参时沿用所选参数文件（含仿真 world profile 合并结果）的 constraint.mode。
            mode = str(backend.get("constraint.mode", "prior_map")).strip().lower()
            source = "params_file rm27_backend constraint.mode"
        if mode not in {"prior_map", "loop", "odometry"}:
            raise ValueError(
                f"navigation needs backend mode prior_map, loop, or odometry, got '{mode}' from {source}")
        if mode == "loop":
            # 方案 A：出生位姿把首段图建在 map 系，回环抑制漂移；地图包只提供 ROG 背景。
            if backend.get("startup_pose.enabled") is not True:
                raise ValueError(
                    "localization_mode:=loop requires rm27_backend startup_pose.enabled=true "
                    "and a measured startup_pose.map_from_base (map<-base_footprint spawn pose) "
                    "in the selected params file or world profile")
            overrides = {"prior_map.file": prior_pcd_file, "constraint.mode": "loop",
                         "output.publish_tf": True}
        elif mode == "odometry":
            # 纯前端里程计模式：只跑前端 Point-LIO，不进行先验地图配准或回环，直接发布 map→odom。
            overrides = {"prior_map.file": prior_pcd_file, "constraint.mode": "odometry",
                         "output.publish_tf": True}
        else:
            # 预处理地图包默认位于 prior_pcd_file + .rm27，也可由 YAML 显式指定。
            overrides = {"prior_map.file": prior_pcd_file, "constraint.mode": "prior_map",
                         "output.publish_tf": True, "recovery.navigation_grid": map_yaml_file}
        save_parameters(context, "backend", overrides=overrides)
        return [LogInfo(msg=f"[launch_bringup] rm27_backend localization mode: {mode} (from {source})"),
                Node(
            package="rm27_backend", executable="rm27_backend_node", name="rm27_backend",
            output="screen", parameters=[configured_params, overrides],
            arguments=["--ros-args", "--log-level", log_level],
            condition=UnlessCondition(use_ground_truth_odom),
        )]

    ld.add_action(OpaqueFunction(function=start_backend))
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)

    return ld
