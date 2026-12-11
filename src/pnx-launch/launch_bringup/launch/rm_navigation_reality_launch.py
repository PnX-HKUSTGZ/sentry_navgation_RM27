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

from launch_bringup_logging.session import begin_session, save_livox_parameters

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def _as_bool(value):
    return value.strip().lower() in {"true", "1", "yes", "on"}


def _validate_launch_contract(context, *args, **kwargs):
    del args, kwargs
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    if namespace:
        raise RuntimeError(
            "Non-empty namespace is not supported by the current single-robot "
            "navigation topic contract. Omit the namespace argument and use its "
            "empty default instead."
        )
    if _as_bool(
        LaunchConfiguration("use_joint_state_pub", default="False").perform(context)
    ) and not _as_bool(
        LaunchConfiguration("use_robot_state_pub", default="True").perform(context)
    ):
        raise RuntimeError(
            "use_joint_state_pub:=true requires use_robot_state_pub:=true so "
            "robot_state_publisher can consume /joint_states and publish robot TF."
        )
    slam = _as_bool(LaunchConfiguration("slam").perform(context))
    navigation_mode = LaunchConfiguration("navigation_mode").perform(context).lower()
    if navigation_mode not in {"legacy", "minco"}:
        raise RuntimeError("navigation_mode must be one of: legacy, minco")
    if slam and navigation_mode != "legacy":
        raise RuntimeError(
            "slam:=true currently supports navigation_mode:=legacy only because "
            "MINCO requires the selected static map as its ROG prior map."
        )
    params_file = LaunchConfiguration("params_file").perform(context)
    if navigation_mode == "minco":
        directory = os.path.join(
            get_package_share_directory("launch_bringup"), "config", "reality"
        )
        if os.path.realpath(params_file) == os.path.realpath(
            os.path.join(directory, "nav2_params.yaml")
        ):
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
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_joint_state_pub = LaunchConfiguration("use_joint_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    navigation_mode = LaunchConfiguration("navigation_mode")
    localization_mode = LaunchConfiguration("localization_mode")
    enable_legacy_terrain = LaunchConfiguration("enable_legacy_terrain")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace. Keep empty for the current single-robot setup.",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether to run SLAM instead of localization",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="highbay",
        description="Select reality map and PCD resource name",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "reality", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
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

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="True",
        description="Whether to start the robot state publisher",
    )

    declare_use_joint_state_pub_cmd = DeclareLaunchArgument(
        "use_joint_state_pub",
        default_value="False",
        description="Whether to start joint_state_publisher with zero gimbal joint states",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_rviz_hardware_acceleration_cmd = DeclareLaunchArgument(
        "rviz_hardware_acceleration",
        default_value="true",
        description="Use VirtualGL / EGL to accelerate RViz when available",
    )

    declare_localization_mode_cmd = DeclareLaunchArgument(
        "localization_mode",
        default_value="auto",
        description="Point-LIO backend localization: auto (default; uses rm27_backend "
        "constraint.mode from the params file), prior_map, loop (startup-pose anchor + "
        "loop closure; needs startup_pose), or odometry (pure Point-LIO frontend + map->odom TF)",
    )

    declare_navigation_mode_cmd = DeclareLaunchArgument(
        "navigation_mode",
        default_value="legacy",
        description="Select legacy or minco navigation",
    )

    declare_enable_legacy_terrain_cmd = DeclareLaunchArgument(
        "enable_legacy_terrain",
        default_value="auto",
        description="Override legacy terrain nodes for the selected navigation mode",
    )

    # Create our own temporary YAML files that include substitutions

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "use_joint_state_pub": use_joint_state_pub,
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
            "rviz_hardware_acceleration": LaunchConfiguration(
                "rviz_hardware_acceleration"
            ),
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "deployment": "reality",
            "navigation_mode": navigation_mode,
            "localization_mode": localization_mode,
            "enable_legacy_terrain": enable_legacy_terrain,
        }.items(),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_joint_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_rviz_hardware_acceleration_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_navigation_mode_cmd)
    ld.add_action(declare_localization_mode_cmd)
    ld.add_action(declare_enable_legacy_terrain_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(OpaqueFunction(function=begin_session, args=["reality"]))
    ld.add_action(OpaqueFunction(function=_validate_launch_contract))
    ld.add_action(OpaqueFunction(function=save_livox_parameters, args=[configured_params]))
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(rviz_cmd)

    return ld
