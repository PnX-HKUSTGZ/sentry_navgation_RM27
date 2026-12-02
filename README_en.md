# RM27 Sentry Navigation

[中文](README.md) · [AI development guide](AGENTS.md) · [Repository review](docs/repository_review_2026-11-05.md)

PnX's RoboMaster RM27 navigation workspace, developed from the PolarBear/PB2025 navigation framework. It includes Livox MID360 LiDAR–inertial odometry, prior-map localization, Nav2 navigation, ROG-map + MINCO + MPC, and Gazebo simulation.

**The current source targets Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic.** The root Dockerfile and CI still use Humble and have not been aligned with the complete current workspace. This guide follows the current launch files, CMake, and YAML; historical documents and validation results must be read in their version context.

## 1. Features and operating modes

Localization and navigation are separate choices: `use_ground_truth_odom` selects the simulation localization source, while `navigation_mode` selects planning and control.

| Scenario | Key settings | Behavior |
| --- | --- | --- |
| Default simulation | `slam:=false use_ground_truth_odom:=true navigation_mode:=legacy` | Gazebo ground-truth localization with the legacy Nav2 stack; useful for navigation and physics checks |
| Point-LIO navigation | `slam:=false use_ground_truth_odom:=false` | Point-LIO with local GICP prior-map alignment; supports `legacy` or `minco` navigation |
| Online mapping | `slam:=true use_ground_truth_odom:=false navigation_mode:=legacy` | Point-LIO and slam_toolbox; saves a 2D map and Point-LIO point clouds |
| Independent backend | YAML `rm27_backend.enabled: true` | Atomic Point-LIO scans, keyframes, a bounded iSAM2 odometry graph, and prior-map registration factors; currently runs alongside navigation without publishing TF |

`legacy` uses `GridBased`/ThetaStar and `FollowPath`/Omni PID, with terrain nodes supplying dynamic obstacles. `minco` uses `MincoPlanner`, ROG-map, and `MincoMpc`: planar trajectory planning and SE(2) MPC, rather than full 3D planning. Modes are selected at startup; there is no automatic runtime fallback, and the old `minco_shadow` mode has been removed.

All four deployment YAML files currently enable the backend. The normal localization launch starts it according to that setting in Point-LIO mode and skips it in ground-truth mode. The backend receives odometry edges plus one global constraint selected by `constraint.mode`: `prior_map` (deployment default, sharing the prior PCD with the relocalization manager; once anchored, the graph lives in `map`, and scan-to-map observations that pass quality, correction-limit, and NIS checks are added to suppress frontend drift), `loop` (Scan Context loop closure ported from z-localization, full graph), or `odometry`. The backend remains a side output; `map → odom` is still published by `relocalization_manager`. See the [backend guide](src/pnx-localization/backend/README.md) and [backend validation](src/pnx-localization/backend/VALIDATION.md).

## 2. Repository and data flow

| Directory | Contents |
| --- | --- |
| `src/pnx-launch/` | `launch_bringup` launch files, four navigation profiles, maps/PCDs, BTs, and RViz; `pnx_sentry_nav` aggregate package; robot description and `ros_interfaces` |
| `src/pnx-localization/` | Point-LIO, local relocalization manager, odometry adaptation, scan generation, independent backend and atomic-frame interfaces |
| `src/pnx-navigation/` | `minco_planner`, `minco_controller`, `fake_vel_transform`, and the legacy controller submodule |
| `src/pnx-perception/` | ROG-map and terrain nodes; Nav2 plugin and point-cloud-to-scan submodules |
| `src/pnx-stimulation/` | `rm_27_stimulation` Harmonic simulation, `ign_sim_pointcloud_tool` conversion, and `rm27_rendering` helpers |
| `src/livox_ros_driver2/` | Livox driver submodule |
| `src/tools/map_edit/` | ROS map editor package |
| `tools/mapping/` | Point-LIO export, ERASOR2, CAD point clouds, and alignment checks; excluded from default colcon discovery |
| `tools/stimulation/` | Simulation, initialization, odometry, and backend benchmarks; the existing directory spelling is intentional |
| `docs/` | Architecture, tuning, historical validation, and map provenance |

Directory names are not always ROS package names: `backend` is `rm27_backend`, and `localization_interfaces` is `rm27_localization_interfaces`. Check `package.xml` and `colcon list --base-paths src`.

```mermaid
flowchart TD
  L[LiDAR + IMU] --> P[Point-LIO]
  P --> I[loam_interface]
  I --> S[sensor_scan_generation]
  I --> R[relocalization_manager]
  P --> B[rm27_backend parallel graph]
  I --> T[terrain legacy]
  P --> M[ROG-map + MINCO]
  T --> N[Nav2 legacy]
  M --> C[MincoMpc]
  N --> V[velocity_smoother]
  C --> V
  V --> F[fake_vel_transform]
  F --> CMD["/cmd_vel"]
```

This diagram describes Point-LIO mode. Ground-truth mode uses `rm27_ground_truth_localizer` for navigation localization inputs; SLAM mode lets slam_toolbox own `map → odom`.

Common topics:

- Simulation sensors: `/livox/lidar`, `/livox/imu`; the converter publishes `/velodyne_points` with `ring/time` fields. GPU scans are instantaneous snapshots and do not establish that real sensor scan deskewing is correct.
- Point-LIO: `/aft_mapped_to_init`, `/cloud_registered`, `/cloud_registered_full`, `/point_lio/diagnostics`.
- Navigation adaptation: `/lidar_odometry`, `/registered_scan`, `/odometry`, `/sensor_scan`.
- Atomic backend input: `/point_lio/backend_frame`, type `rm27_localization_interfaces/msg/FrontendFrame`; backend outputs are `~/odometry`, `~/keyframes`, and `~/diagnostics`.
- Main velocity chain: `/cmd_vel_controller → /cmd_vel_nav2_result → /cmd_vel`.

## 3. Environment and build

### 3.1 Source and dependencies

These commands build from the repository root. For an existing workspace, enter its checkout instead; do not copy old `build/` or `install/` artifacts.

```bash
mkdir -p ~/nav_ws
cd ~/nav_ws
git clone --recurse-submodules https://github.com/PnX-HKUSTGZ/sentry_navgation_RM27.git sentry-navigation-RM27
cd sentry-navigation-RM27
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
```

Before building:

- Install ROS 2 Jazzy and Gazebo Harmonic/`ros_gz` dependencies. Simulation CMake explicitly requires `gz-sim8`, `gz-msgs10`, and `gz-transport13`; it no longer uses Gazebo Classic.
- Initialize the four submodules in [.gitmodules](.gitmodules). Follow the Livox submodule's own instructions for Livox SDK2 and its ROS 2 driver, and ensure colcon discovers the driver package.
- `rm27_backend` needs GTSAM 4.2, TBB, Eigen, and PCL. Point-LIO joint initialization also needs yaml-cpp, nanoflann, and glog. Follow the [backend dependency guide](src/pnx-localization/backend/README.md) for GTSAM. The user-local bootstrap supports Noble amd64 only.
- `relocalization_manager` fetches small_gicp through CMake FetchContent, requiring source access on first configuration; it currently tracks `master`. A separate manual small_gicp installation is unnecessary for normal builds.
- Resolve rosdep failures. `-r` continues processing other dependencies; it does not make failed dependencies optional.

```bash
colcon list --base-paths src
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
```

Source ROS and this workspace in each subsequent terminal. `--symlink-install` helps with installed launch/YAML edits; new files, CMake, interfaces, and C++ changes still require rebuilding. For a partial first build, use `--packages-up-to` to include workspace dependencies. Use `--packages-select` when those dependencies have already been built and sourced.

### 3.2 Map resources

Occupancy maps live in `src/pnx-launch/launch_bringup/map/{simulation,reality}/`, and prior clouds in that package's `pcd/` directory. PCDs, occupancy maps, and simulation collisions must share units and coordinate conventions.

| Resource | Current state |
| --- | --- |
| Historical RMUC2026 prior | Previous PCD/manifest remain for reproduction; the former global relocalization experiment assets have been removed |
| RMUL2027 | Tracked PGM/YAML, PCD, and world configuration; standalone simulation and ordinary navigation entries exist |
| RMUC2027 | PCD/manifest sampled from the current RM27 simulation meshes, about 5.98 MB; the default world, occupancy maps, and cloud all use `RMUC2027` |
| Physical highbay/highbay2 | Occupancy maps exist; the physical PCD directory contains only a placeholder, so supply the actual prior |
| Other historical worlds | Listed in `config/worlds.yaml`; some lack `nav_world` or a matching PCD and cannot be assumed to support combined navigation |

The current `RMUC2027.pcd` samples the actual RM27 visual meshes loaded by the RMUC2027 world. Coordinate checks, Point-LIO/GICP, and short round-trip navigation passed. Both MINCO and legacy RMUC2027 profiles use an identity prior transform; continue launching `world:=RMUC2027`. See [simulation prior validation](docs/rmuc2027_simulation_pointcloud.md). The failed compatibility checks for the previous official CAD prior remain in the [historical CAD report](docs/rmuc2027_cad_pointcloud.md).

### 3.3 Refreshing the localization bundle after map edits

In Point-LIO localization mode (`use_ground_truth_odom:=false`, both simulation and the physical robot), `rm27_backend` loads an offline bundle from `<prior_pcd_file>.rm27/`. The bundle records SHA256 digests of the PGM, grid YAML, and PCD, plus the `map_from_pcd` used at generation time. Its recovery views and coverage are also computed from that grid. If any of these change, the backend reports `bundle digest mismatch` or `bundle and runtime map_from_pcd differ` and keeps `map_ready=0`. It then never publishes `map → odom`, and navigation waits for the `map` frame indefinitely. **Regenerate the bundle after every PGM/YAML/PCD edit or `prior_map.transform` change.** GT mode and `slam:=true` do not read the bundle.

`*.pcd.rm27/` is git-ignored and is not distributed with commits. Run the refresh locally after pulling new maps as well.

```bash
source /opt/ros/jazzy/setup.bash
# After editing any occupancy map or PCD, just run this: it scans every map for both deployments and rebuilds only stale bundles
python3 tools/mapping/refresh_relocalization_bundle.py
source install/setup.bash   # required in every new terminal before launching
```

Without arguments, the script processes every grid under `map/{simulation,reality}/` that has a same-named `pcd/<deploy>/<name>.pcd`. Grid-only maps are reported as `[skip]`; they cannot be used for Point-LIO localization anyway. It ends with a per-map status: `ok` (nothing to do), `updated` (rebuilt), `stale` (out of date under `--check`), or `error`. Common options:

| Option | Effect |
| --- | --- |
| `--check` | Report only. Exit 0 if everything is current, 1 if anything is stale, 2 on errors; suitable as a pre-launch check |
| `--deploy simulation` / `--deploy reality` | Limit to one deployment |
| `--map-name <name>` | Limit to one map; the name is the basename of `map/<deploy>/<name>.yaml` (the `nav_world` key in simulation) |
| `--grid <yaml> --pcd <pcd> [--deploy reality]` | Maps outside the default layout, e.g. a physical run with `prior_pcd_file:=/abs/x.pcd`; `--deploy` selects that side's params files |
| `--force` | Rebuild even when current |
| `--spacing <m>` | Rerun with a smaller view spacing when coverage is insufficient |
| `--no-build` | Skip rebuilding `launch_bringup` |

## 4. Running

Watch the `[NAV]` status line after startup. The `Navigation logs` message gives the archive directory for this run. For localization, planning and stop reasons, see the [navigation log guide (Chinese)](src/pnx-launch/launch_bringup/NAVIGATION_LOGS.md).

All commands below assume a built and sourced workspace. Keep the single-robot namespace at its empty default by **omitting `namespace`**. Nonempty namespaces are rejected; the multi-robot entry is outside the current supported setup.

### 4.1 Ordinary simulation

Start with ground-truth localization and legacy navigation:

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py \
  world:=RMUC2027 navigation_mode:=legacy \
  use_ground_truth_odom:=true gui:=false use_rviz:=true
```

Explicitly enable Point-LIO when checking the estimation pipeline, for example with MINCO:

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py \
  world:=RMUC2027 navigation_mode:=minco \
  use_ground_truth_odom:=false gui:=false use_rviz:=true
```

If Gazebo and the robot are already running, start navigation alone:

```bash
ros2 launch launch_bringup rm_navigation_simulation_launch.py \
  world:=RMUC2027 navigation_mode:=minco use_ground_truth_odom:=false
```

The ordinary GICP manager performs local alignment only. Supply a sufficiently close initial pose through YAML `init_pose` or RViz **2D Pose Estimate**. After localization is ready, send a **Nav2 Goal**. Successful ground-truth navigation does not validate Point-LIO accuracy.

### 4.2 Mapping

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py \
  world:=RMUC2027 slam:=true navigation_mode:=legacy \
  use_ground_truth_odom:=false gui:=false use_rviz:=true
```

SLAM supports legacy navigation only and is incompatible with ground-truth odometry. slam_toolbox dynamically publishes `map → odom`; this is not a static transform.

Save the occupancy map from another sourced terminal:

```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/my_map \
  --ros-args -p use_sim_time:=true
```

Mapping enables Point-LIO's `pcd_save.pcd_save_en`. On exit, accumulated points are saved under the source tree at `src/pnx-localization/point_lio/PCD/scans.pcd`, using the compile-time `ROOT_DIR`. Check save conditions, source-path writability, and shutdown logs separately: saving the occupancy map does not establish that a PCD was saved. More complete export, dynamic-object removal, and provenance tools live in `tools/mapping/` and are separate from this minimal workflow.

### 4.3 Physical robot

Configure [MID360 networking and compensation](src/pnx-launch/launch_bringup/config/reality/mid360_user_config.json), extrinsics, robot TF, occupancy map, and prior cloud first. This example explicitly disables the bundled robot description and assumes the complete robot system already publishes TF:

```bash
ros2 launch launch_bringup rm_navigation_reality_launch.py \
  world:=highbay2 navigation_mode:=minco slam:=false \
  prior_pcd_file:=/absolute/path/to/highbay2.pcd \
  use_robot_state_pub:=false
```

Physical mapping:

```bash
ros2 launch launch_bringup rm_navigation_reality_launch.py \
  slam:=true navigation_mode:=legacy use_robot_state_pub:=false
```

The source default for `use_robot_state_pub` is actually `true`. Calibrate the fixed `sentry_robot_description` model before using it. The physical example description, articulated simulation, and driver compensation have separate settings; the old README's universal mounting offset/roll does not apply. The current driver JSON specifies `roll: 45.0`, which is not evidence of completed hardware calibration. Avoid compensating the same rotation twice in the driver and TF. The simulated LiDAR defaults to `[0, 0.126, 0.130] m` and roll `-30°` relative to `gimbal_yaw`; do not copy that configuration to hardware without calibration.

### 4.4 Loop-closure localization (localization_mode:=loop)

`localization_mode:=loop` uses the known startup pose to place the first node of the backend pose graph directly in the map frame. Scan Context loop closures then limit drift; there is no prior-map registration. It works in simulation and on the physical robot. Alternatively, omit the argument and set `rm27_backend` `constraint.mode: loop` in the params file; the launch log prints the selected mode and where it came from:

```bash
# Simulation
ros2 launch rm_27_stimulation sim_with_nav.launch.py world:=RMUC2027 \
  use_ground_truth_odom:=false navigation_mode:=minco localization_mode:=loop
# Physical robot (the params must contain the measured startup pose)
ros2 launch launch_bringup rm_navigation_reality_launch.py \
  world:=highbay2 navigation_mode:=minco slam:=false localization_mode:=loop
```

Requirements:

- In the selected params file or simulation world profile, `rm27_backend` must set `startup_pose.enabled: true`, and `startup_pose.map_from_base` must be the measured map←base_footprint startup pose. Otherwise launch fails. The simulation RMUC2027/RMUL2027 profiles already define it; the physical YAML disables it by default, so fill it in yourself.
- The map bundle is still required: its `map.pcd` is the fixed map-frame background for the MINCO/ROG vehicle layer, and ROG refuses to plan without it. The backend checks only the source PCD and `prior_map.transform`, not the grid, so PGM-only edits do not affect loop mode. `refresh_relocalization_bundle.py` from §3.3 checks both the bundle and the startup pose; its `[loop]` lines report whether the startup pose is enabled and lies in free grid space.

Runtime behavior:

- At startup the anchor is computed from the same-time `camera_init→base_footprint` transform. The frontend must still be in its first epoch and must not have moved more than `loop.anchor.max_startup_offset` (1 m by default); otherwise the startup anchor is not used.
- If the backend graph fails and starts a new segment, the last trusted map←world is reused while the frontend identity is unchanged.
- On a frontend reset or restart, the backend continues automatically on the assumption that the robot has not moved, provided that the robot was stationary during the last ~0.5 s before the reset (linear speed ≤ `loop.anchor.reset_max_speed`, 0.05 m/s; angular speed ≤ `reset_max_angular_speed_deg`, 5°/s), the first new-epoch frame is within `reset_max_offset` (0.2 m) of the new origin, and the gap since the last pre-reset frame is ≤ `reset_max_gap` (10 s). Keep the robot stopped during the reset.
- Otherwise (a reset while driving or spinning in place, or a frontend continuity break) the state becomes `LOST`, trusted TF stops, and `fake_vel_transform` stops the robot. Re-anchor with `/initialpose` in RViz at the robot's actual position. After a loss while driving, the frozen pose lags the real position (about 1 m in simulation), so do not click on the frozen pose.
- If one loop correction moves the output by more than `loop.anchor.jump_translation` (0.5 m) or `jump_rotation_deg` (10°), the localization generation increases and downstream motion waits for a new plan.

Limitations: the anchor comes from the startup pose or manual input and is **not verified against the map**; the status reason says `not map-verified`. Loop closures only pull the robot back onto its own history, so first-pass drift is not corrected. Accuracy depends on the startup pose and Point-LIO drift; this mode does not replace `prior_map` global localization.

## 5. Common launch arguments

Check each entry's `--show-args`; top-level launches do not forward every internal parameter:

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py --show-args
ros2 launch launch_bringup rm_navigation_reality_launch.py --show-args
```

| Argument | Current default / constraint |
| --- | --- |
| `world` | Simulation: `RMUC2027`; hardware: `highbay` |
| `nav_world` | Combined simulation: `auto`, resolved from `config/worlds.yaml` |
| `slam` | `false`; requires legacy and Point-LIO when enabled |
| `navigation_mode` | `legacy` or `minco`; default `legacy` |
| `use_ground_truth_odom` | Simulation default `true`; explicitly set `false` for Point-LIO validation |
| `localization_mode` | Point-LIO backend localization: `auto` by default, which uses `rm27_backend` `constraint.mode` from the selected params file (including the simulation world profile); pass `prior_map` or `loop` (see 4.4) to override it. An explicit `loop` requires `use_ground_truth_odom:=false` and `slam:=false` |
| `namespace` | Empty default; omit it. Nonempty values are rejected |
| `use_sim_time` | Simulation `true`; hardware `false` |
| `params_file` | Selects simulation/reality `nav2_params.yaml` or `minco_params.yaml` by mode; custom MINCO files must be complete profiles |
| `map` / `prior_pcd_file` | Navigation entries select defaults by world; RMUC2027 uses the RMUC2027 grid and RMUC2027 cloud. Pass custom paths to those entries. The combined simulation entry does not provide generic forwarding arguments with these names |
| `gui` / `use_rviz` | Combined simulation defaults `false` / `true`; set both to `false` without a display |
| `use_robot_state_pub` | Physical entry only; source default `true`; explicitly disable when TF is supplied elsewhere |
| `enable_legacy_terrain` | `auto`: on for legacy, off for MINCO |
| `autostart` / `use_composition` / `use_respawn` | `true` / `false` / `false` |

The four navigation profiles are under [config](src/pnx-launch/launch_bringup/config). Launch also applies world and Point-LIO input profiles and generates temporary YAML. Inspect the parameters actually passed to nodes when debugging.

## 6. Development, validation, and limitations

Read [AGENTS.md](AGENTS.md) first. Example package checks after building with testing enabled:

```bash
colcon test --packages-select point_lio rm27_backend rog_map \
  minco_planner minco_controller fake_vel_transform \
  loam_interface sensor_scan_generation relocalization_manager \
  launch_bringup rm_27_stimulation rm27_rendering \
  --event-handlers console_direct+
colcon test-result --verbose
```

Simulation/backend performance entries are in `tools/stimulation/benchmark_*.py`. Use a separate ROS domain and output directory, and record maps, parameters, localization mode, simulation time, and wall time.

The documentation review on 2026-11-05 reran **169 passing** tool/station submaps tests. The explicitly selected launch, handoff, and rendering tests produced **91 passes and 17 failures** (global relocalization, its tools, and the handoff tests have since been removed, so these numbers are historical only). Optional CAD tests were not completed because the system Python lacks `shapely`. The 17 failures include configuration assertions and collision-structure differences and must not all be dismissed as harmless old tests. This change updates documentation only; it does not tune motion parameters or weaken assertions. See the [review record](docs/repository_review_2026-11-05.md) for commands, impact, and priorities. No fresh complete build, Gazebo navigation acceptance run, or physical-robot test was performed for this review.

Additional limitations:

- Simulation MINCO currently sets `projection.vehicle_height` to `0.040 m`, while the model declares `folded_vehicle_height=0.240 m`. Clearance tests fail as well; full-vehicle low-ceiling traversal is not established by this configuration.
- Synthetic/simulation results for the backend and joint initialization do not replace hardware validation. A coordinate-consistency risk remains documented for fixed nonzero LiDAR–IMU extrinsics.
- `tools/reality/start_nav.bash` and `tools/stimulation/start_nav_stimulation.bash` contain machine-specific paths and broad process cleanup. Prefer the direct launch commands above.
- The root Dockerfile clones source from a remote repository and retains Humble. Old upstream images do not represent this checkout, and CI does not cover the current complete launch and backend pipeline.

## 7. Further reading and licenses

- [Localization index](src/pnx-localization/README.md), [local GICP manager](src/pnx-localization/relocalization_manager/README.md), and [atomic-frame interface](src/pnx-localization/localization_interfaces/README.md).
- [ROG/MINCO architecture](docs/rog_minco_navigation_architecture.md) and [tuning/debugging](docs/rog_minco_tuning_debug_guide.md): these include historical sections; current source controls modes and parameters.
- [Simulation package](src/pnx-stimulation/rm_27_stimulation/README.md), [RMUL2027 world](docs/rmul2027_simulation_world.md), and [gimbal controls](docs/simulation_gimbal_controls.md).

The root [LICENSE](LICENSE) is Apache-2.0; components and datasets retain their own licenses. In particular, Point-LIO's joint initialization core has [GPL-2.0-only provenance and licensing](src/pnx-localization/point_lio/third_party/zlio_startup/README.md), and official CAD-derived data has separate attribution and usage terms. Do not label every file in the workspace Apache-2.0. Thanks to PolarBear navigation, Nav2, Point-LIO, ROG-map, small_gicp, GTSAM, ZLIO, and related upstream projects.
