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

from launch_bringup_logging.session import begin_session, console_color, start_monitor

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import ReplaceString, RewrittenYaml


def _as_bool(value):
    return value.strip().lower() in {"true", "1", "yes", "on"}


def _validate_launch_contract(context):
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    if namespace:
        raise RuntimeError(
            "This RM27 navigation stack currently requires the namespace launch "
            "argument to keep its empty default. Its "
            "sensor, localization, and chassis topics use the "
            "single-robot global contract; a partial namespace would be unsafe."
        )

    slam = _as_bool(LaunchConfiguration("slam").perform(context))
    navigation_mode = LaunchConfiguration("navigation_mode").perform(context).lower()
    if navigation_mode not in {"legacy", "minco"}:
        raise RuntimeError("navigation_mode must be one of: legacy, minco")
    use_ground_truth = _as_bool(
        LaunchConfiguration("use_ground_truth_odom").perform(context)
    )
    if slam and use_ground_truth:
        raise RuntimeError(
            "slam:=true and use_ground_truth_odom:=true are mutually exclusive: "
            "both pipelines would publish the map->odom localization transform."
        )
    localization_mode = (
        LaunchConfiguration("localization_mode", default="auto")
        .perform(context).strip().lower()
    )
    if localization_mode not in {"auto", "prior_map", "loop", "odometry"}:
        raise RuntimeError(
            "localization_mode must be one of: auto, prior_map, loop, odometry"
        )
    if localization_mode in {"loop", "odometry"} and (slam or use_ground_truth):
        raise RuntimeError(
            f"localization_mode:={localization_mode} selects the Point-LIO backend; it is "
            "mutually exclusive with slam:=true and use_ground_truth_odom:=true."
        )
    if slam and navigation_mode != "legacy":
        raise RuntimeError(
            "slam:=true currently supports navigation_mode:=legacy only. MINCO "
            "fuses the selected static map into ROG-map and requires a stable "
            "map-to-odometry frame relationship."
        )
    params_file = LaunchConfiguration("params_file").perform(context)
    if navigation_mode == "minco":
        directory = os.path.join(
            get_package_share_directory("launch_bringup"),
            "config",
            LaunchConfiguration("deployment").perform(context).lower(),
        )
        default_base = os.path.join(
            get_package_share_directory("launch_bringup"),
            "config",
            "reality",
            "nav2_params.yaml",
        )
        if os.path.realpath(params_file) in {
            os.path.realpath(os.path.join(directory, "nav2_params.yaml")),
            os.path.realpath(default_base),
        }:
            return [
                SetLaunchConfiguration(
                    "params_file", os.path.join(directory, "minco_params.yaml")
                )
            ]
    return []


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("launch_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    cmd_vel_smoothed_topic = LaunchConfiguration("cmd_vel_smoothed_topic")
    use_ground_truth_odom = LaunchConfiguration("use_ground_truth_odom")
    deployment = LaunchConfiguration("deployment")
    navigation_mode = LaunchConfiguration("navigation_mode")
    localization_mode = LaunchConfiguration("localization_mode")
    enable_legacy_terrain = LaunchConfiguration("enable_legacy_terrain")

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file}

    # Only it applies when `namespace` is not empty.
    # '<robot_namespace>' keyword shall be replaced by 'namespace' launch argument
    # in config file 'nav2_multirobot_params.yaml' as a default & example.
    # User defined config file should contain '<robot_namespace>' keyword for the replacements.
    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("")},
        condition=IfCondition(EqualsSubstitution(namespace, "")),
    )

    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("/", namespace)},
        condition=IfCondition(NotEqualsSubstitution(namespace, "")),
    )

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

    declare_slam_cmd = DeclareLaunchArgument(
        "slam", default_value="False", description="Whether run a SLAM"
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map", description="Full path to map yaml file to load"
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file", description="Full path to prior PCD file to load"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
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
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    declare_cmd_vel_smoothed_topic_cmd = DeclareLaunchArgument(
        "cmd_vel_smoothed_topic",
        default_value="cmd_vel_nav2_result",
        description="Output topic for nav2_velocity_smoother",
    )

    declare_use_ground_truth_odom_cmd = DeclareLaunchArgument(
        "use_ground_truth_odom",
        default_value="False",
        description="Use the Gazebo-only ground-truth localization pipeline",
    )

    declare_deployment_cmd = DeclareLaunchArgument(
        "deployment",
        default_value="reality",
        description="Select reality or simulation MINCO topic/frame profile",
    )

    declare_navigation_mode_cmd = DeclareLaunchArgument(
        "navigation_mode",
        default_value="legacy",
        description="Select legacy or minco navigation",
    )

    declare_localization_mode_cmd = DeclareLaunchArgument(
        "localization_mode",
        default_value="auto",
        description="Point-LIO backend localization: auto (default; uses rm27_backend "
        "constraint.mode from the params file), prior_map, loop (startup-pose anchor + "
        "loop closure; needs startup_pose), or odometry (pure Point-LIO frontend + map->odom TF)",
    )

    declare_enable_legacy_terrain_cmd = DeclareLaunchArgument(
        "enable_legacy_terrain",
        default_value="auto",
        description="Override legacy terrain nodes for the selected navigation mode",
    )

    # Specify the actions
    bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(namespace=namespace),
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            Node(
                condition=IfCondition(use_composition),
                name="nav2_container",
                package="rclcpp_components",
                # ROG-map uses separate callback groups inside the MINCO
                # planner. A multi-threaded container preserves that contract
                # when composed bringup is requested.
                executable="component_container_mt",
                parameters=[configured_params, {"autostart": autostart}],
                arguments=["--ros-args", "--log-level", log_level],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "slam_launch.py")
                ),
                condition=IfCondition(slam),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "use_respawn": use_respawn,
                    "params_file": params_file,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "localization_launch.py")
                ),
                condition=UnlessCondition(slam),
                launch_arguments={
                    "namespace": namespace,
                    "map": map_yaml_file,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "prior_pcd_file": prior_pcd_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                    "cmd_vel_smoothed_topic": cmd_vel_smoothed_topic,
                    "slam": slam,
                    "use_ground_truth_odom": use_ground_truth_odom,
                    "localization_mode": localization_mode,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "navigation_launch.py")
                ),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "map": map_yaml_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                    "cmd_vel_smoothed_topic": cmd_vel_smoothed_topic,
                    "slam": slam,
                    "use_ground_truth_odom": use_ground_truth_odom,
                    "deployment": deployment,
                    "navigation_mode": navigation_mode,
                    "enable_legacy_terrain": enable_legacy_terrain,
                }.items(),
            ),
        ]
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_cmd_vel_smoothed_topic_cmd)
    ld.add_action(declare_use_ground_truth_odom_cmd)
    ld.add_action(declare_deployment_cmd)
    ld.add_action(declare_navigation_mode_cmd)
    ld.add_action(declare_localization_mode_cmd)
    ld.add_action(declare_enable_legacy_terrain_cmd)
    ld.add_action(OpaqueFunction(function=_validate_launch_contract))

    # Add the actions to launch all of the navigation nodes
    ld.add_action(OpaqueFunction(function=begin_session))
    ld.add_action(OpaqueFunction(function=start_monitor))
    ld.add_action(bringup_cmd_group)

    return ld
