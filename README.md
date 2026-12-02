# RM27 哨兵导航

[English](README_en.md) · [AI 开发指南](AGENTS.md) · [审查记录](docs/repository_review_2026-11-05.md)

PnX RoboMaster RM27 导航工作区，基于 PolarBear/PB2025 导航框架继续开发，包含 Livox MID360 激光惯性里程计、先验地图定位、Nav2 导航、ROG-map + MINCO + MPC，以及 Gazebo 仿真。

**当前源码面向 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。** 根目录 Dockerfile 和 CI 仍沿用 Humble 配置，尚未与当前完整工作区对齐。本文以当前 launch、CMake 和 YAML 为准；历史文档中的参数及验收结果需要结合对应版本阅读。

## 1. 功能与运行模式

定位来源与导航模式分别选择：`use_ground_truth_odom` 决定仿真定位来源，`navigation_mode` 决定规划控制链。

| 场景 | 关键参数 | 实际行为 |
| --- | --- | --- |
| 默认仿真 | `slam:=false use_ground_truth_odom:=true navigation_mode:=legacy` | Gazebo 真值定位，旧版 Nav2 规划控制；用于导航与物理仿真检查 |
| Point-LIO 导航 | `slam:=false use_ground_truth_odom:=false` | Point-LIO + 局部 GICP 先验匹配；导航可选 `legacy` 或 `minco` |
| 在线建图 | `slam:=true use_ground_truth_odom:=false navigation_mode:=legacy` | Point-LIO + slam_toolbox；保存二维地图及 Point-LIO 点云 |
| 独立后端 | YAML 中 `rm27_backend.enabled: true` | Point-LIO 原子扫描、关键帧、有界 iSAM2 里程计图及先验地图配准因子；当前旁路输出，不发布 TF |

`legacy` 使用 `GridBased`/ThetaStar 与 `FollowPath`/Omni PID，动态障碍来自 terrain 链。`minco` 使用 `MincoPlanner`、ROG-map 与 `MincoMpc`，是平面轨迹规划和 SE(2) MPC，不能等同于完整三维规划。两种模式在启动时选择；当前没有在线自动回退，旧 `minco_shadow` 模式已移除。

当前四份部署 YAML 均启用后端配置，普通定位 launch 在 Point-LIO 模式下按该开关启动后端；真值模式跳过。后端接入里程计边，并由 `constraint.mode` 三选一全局约束：`prior_map`（部署默认，与定位管理器共用先验 PCD；锚定后图建立在 `map` 系，经质量、校正上限和 NIS 验收的 scan-to-map 观测入图以抑制前端漂移）、`loop`（照搬 z-localization 的 Scan Context 回环，全图）或 `odometry`。后端仍为旁路，`map → odom` 继续由 `relocalization_manager` 发布。详见 [后端说明](src/pnx-localization/backend/README.md) 和 [后端验收](src/pnx-localization/backend/VALIDATION.md)。

## 2. 仓库结构与数据流

| 目录 | 内容 |
| --- | --- |
| `src/pnx-launch/` | `launch_bringup` 启动、四份导航配置、地图/PCD、BT、RViz；`pnx_sentry_nav` 功能集合包；机器人描述与 `ros_interfaces` |
| `src/pnx-localization/` | Point-LIO、局部重定位管理器、里程计转换、扫描生成、独立后端及原子帧接口 |
| `src/pnx-navigation/` | `minco_planner`、`minco_controller`、`fake_vel_transform`；旧版控制器子模块 |
| `src/pnx-perception/` | ROG-map、terrain 节点；Nav2 插件及点云转扫描子模块 |
| `src/pnx-stimulation/` | `rm_27_stimulation` Harmonic 仿真、`ign_sim_pointcloud_tool` 点云转换、`rm27_rendering` 渲染辅助 |
| `src/livox_ros_driver2/` | Livox 驱动子模块 |
| `src/tools/map_edit/` | 地图编辑 ROS 包 |
| `tools/mapping/` | Point-LIO 导出、ERASOR2、CAD 点云与对齐检查；不属于默认 colcon 构建 |
| `tools/stimulation/` | 仿真、初始化、里程计和后端基准脚本；目录名保留项目现有拼写 |
| `docs/` | 架构、调参、历史验证及地图来源记录 |

目录名不总等于 ROS 包名：`backend` 对应 `rm27_backend`，`localization_interfaces` 对应 `rm27_localization_interfaces`。以 `package.xml` 和 `colcon list --base-paths src` 为准。

```mermaid
flowchart TD
  L[LiDAR + IMU] --> P[Point-LIO]
  P --> I[loam_interface]
  I --> S[sensor_scan_generation]
  I --> R[relocalization_manager]
  P --> B[rm27_backend 旁路图]
  I --> T[terrain legacy]
  P --> M[ROG-map + MINCO]
  T --> N[Nav2 legacy]
  M --> C[MincoMpc]
  N --> V[velocity_smoother]
  C --> V
  V --> F[fake_vel_transform]
  F --> CMD["/cmd_vel"]
```

这是 Point-LIO 模式的数据关系图。真值模式由 `rm27_ground_truth_localizer` 提供导航定位输入；SLAM 模式由 slam_toolbox 管理 `map → odom`。

常用话题：

- 仿真传感器：`/livox/lidar`、`/livox/imu`；点云转换器输出带 `ring/time` 的 `/velodyne_points`。GPU 扫描按瞬时帧处理，不能直接用它证明实车扫描去畸变正确。
- Point-LIO：`/aft_mapped_to_init`、`/cloud_registered`、`/cloud_registered_full`、`/point_lio/diagnostics`。
- 导航适配：`/lidar_odometry`、`/registered_scan`、`/odometry`、`/sensor_scan`。
- 原子后端输入：`/point_lio/backend_frame`，类型 `rm27_localization_interfaces/msg/FrontendFrame`；后端输出 `~/odometry`、`~/keyframes`、`~/diagnostics`。
- 速度主链：`/cmd_vel_controller → /cmd_vel_nav2_result → /cmd_vel`。

## 3. 环境与构建

### 3.1 获取源码与依赖

以下命令从仓库根目录构建；如果已有工作区，直接进入现有 checkout，不要复制旧的 `build/`、`install/`。

```bash
mkdir -p ~/nav_ws
cd ~/nav_ws
git clone --recurse-submodules https://github.com/PnX-HKUSTGZ/sentry_navgation_RM27.git sentry-navigation-RM27
cd sentry-navigation-RM27
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
```

构建前检查：

- 安装 ROS 2 Jazzy 与 Gazebo Harmonic/`ros_gz` 依赖。仿真 CMake 明确依赖 `gz-sim8`、`gz-msgs10`、`gz-transport13`，不再使用 Gazebo Classic。
- 四个子模块由 [.gitmodules](.gitmodules) 管理。按 Livox 子模块自身说明准备 Livox SDK2 和 ROS 2 驱动；确认 colcon 能发现驱动包。
- `rm27_backend` 需要 GTSAM 4.2、TBB、Eigen、PCL；Point-LIO 联合初始化还需要 yaml-cpp、nanoflann、glog。GTSAM 可按 [后端依赖说明](src/pnx-localization/backend/README.md) 安装。用户目录 bootstrap 仅支持 Noble amd64，不是跨平台安装器。
- `relocalization_manager` 通过 CMake FetchContent 获取 small_gicp，首次配置需要访问源码，目前跟踪 `master`；正常构建无需再手动安装一份 small_gicp。
- 检查 rosdep 的失败项；`-r` 仅继续处理其他依赖，不表示失败项可以忽略。

```bash
colcon list --base-paths src
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
```

后续每个终端均需加载 ROS 与本工作区。`--symlink-install` 方便修改已安装的 launch/YAML；新增文件、CMake、消息或 C++ 修改仍需重建。只构建一组包时，首次构建用 `--packages-up-to` 带上工作区依赖；`--packages-select` 适用于其依赖已经构建并加载的环境。

### 3.2 地图资源

导航栅格位于 `src/pnx-launch/launch_bringup/map/{simulation,reality}/`，先验位于同包的 `pcd/`。PCD、二维地图、仿真碰撞模型必须使用一致的单位和坐标约定。

| 资源 | 当前状态 |
| --- | --- |
| RMUC2026 历史点云 | 保留旧 PCD/manifest 供复现；原全局重定位实验资源已删除 |
| RMUL2027 | 已跟踪 PGM/YAML、PCD 与世界配置，支持独立仿真和普通导航入口 |
| RMUC2027 | 从当前 RM27 仿真网格生成的 PCD/manifest，约 5.98 MB；默认场景、PGM/YAML 与点云统一使用 `RMUC2027` |
| 实车 highbay/highbay2 | 有二维地图；实车 PCD 目录只有占位文件，需要提供实际先验 |
| 其他历史世界 | 见 `config/worlds.yaml`；部分没有 `nav_world` 或配套 PCD，不能假定均可一键导航 |

当前 `RMUC2027.pcd` 从 RMUC2027 世界实际加载的 RM27 视觉网格采样，已通过坐标、Point-LIO/GICP 与短程往返导航检查。MINCO 和 legacy 的 RMUC2027 profile 均使用零先验变换；启动仍用 `world:=RMUC2027`。生成与验证见 [仿真点云说明](docs/rmuc2027_simulation_pointcloud.md)。旧官方 CAD 点云的严格兼容性失败结论见 [历史 CAD 报告](docs/rmuc2027_cad_pointcloud.md)。

### 3.3 修改栅格地图或先验 PCD 后更新定位地图包

Point-LIO 定位模式（`use_ground_truth_odom:=false`，仿真和实车都是）下，`rm27_backend` 从 `<prior_pcd_file>.rm27/` 读取离线地图包。地图包记录了 PGM、栅格 YAML、PCD 的 SHA256，以及生成时的 `map_from_pcd`；恢复视点和覆盖率也是按当时的栅格计算的。只要其中任何一项变了，后端就会报 `bundle digest mismatch` 或 `bundle and runtime map_from_pcd differ`，保持 `map_ready=0`，不发布 `map → odom`，导航会一直等待 `map` 帧。所以**每次修改 PGM/YAML/PCD，或调整 `prior_map.transform`，都要重新生成地图包**。GT 模式和 `slam:=true` 不读取地图包。

`*.pcd.rm27/` 被 `.gitignore` 忽略，不随提交分发；拉取新地图后也要在本机执行一次。

```bash
source /opt/ros/jazzy/setup.bash
# 改完任意栅格地图或 PCD 后，直接运行即可：自动扫描仿真和实车两侧所有地图，只重建过期的
python3 tools/mapping/refresh_relocalization_bundle.py
source install/setup.bash   # 每个新终端启动前都要执行
```

不带参数时，脚本处理 `map/{simulation,reality}/` 下所有有同名 `pcd/<deploy>/<名字>.pcd` 的栅格，只有栅格、没有 PCD 的地图会显示 `[skip]`（它们本来就不能用于 Point-LIO 定位）。最后打印每张图的状态：`ok`（无需更新）、`updated`（已重建）、`stale`（`--check` 时过期）、`error`。常用选项：

| 选项 | 作用 |
| --- | --- |
| `--check` | 只检查不修改；全部最新返回 0，有过期返回 1，出错返回 2，可用于启动前自检 |
| `--deploy simulation` / `--deploy reality` | 只处理仿真或实车一侧 |
| `--map-name <名字>` | 只处理一张图；名字即 `map/<deploy>/<名字>.yaml` 的文件名，仿真里对应 `nav_world` |
| `--grid <yaml> --pcd <pcd> [--deploy reality]` | 处理不在默认目录的地图，例如实车用 `prior_pcd_file:=/abs/x.pcd` 启动时；`--deploy` 用于选择该侧参数文件 |
| `--force` | 即使最新也重建 |
| `--spacing <米>` | 覆盖率不足时减小视点间距后重跑 |
| `--no-build` | 不重建 `launch_bringup` |

## 4. 启动

启动后看终端的 `[NAV]` 状态行。每次运行的归档目录由 `Navigation logs` 打印，定位、规划和停车原因的读法见[导航日志阅读指南](src/pnx-launch/launch_bringup/NAVIGATION_LOGS.md)。

下列命令均假设已构建并加载工作区。单机器人保持默认空 namespace，**省略 `namespace` 参数**；非空值会被拒绝，多机器人入口不属于当前支持范围。

### 4.1 普通仿真

先用默认真值定位运行旧版导航：

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py \
  world:=RMUC2027 navigation_mode:=legacy \
  use_ground_truth_odom:=true gui:=false use_rviz:=true
```

检查真实估计链时，显式启用 Point-LIO，例如 MINCO：

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py \
  world:=RMUC2027 navigation_mode:=minco \
  use_ground_truth_odom:=false gui:=false use_rviz:=true
```

若 Gazebo 与机器人已启动，单独运行导航：

```bash
ros2 launch launch_bringup rm_navigation_simulation_launch.py \
  world:=RMUC2027 navigation_mode:=minco use_ground_truth_odom:=false
```

普通 GICP 管理器只做局部校准，需要 YAML `init_pose` 或 RViz **2D Pose Estimate** 提供接近真实位姿的初值。定位就绪后，通过 **Nav2 Goal** 发送导航目标。默认真值模式运行成功不能作为 Point-LIO 精度验证。

### 4.2 建图

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py \
  world:=RMUC2027 slam:=true navigation_mode:=legacy \
  use_ground_truth_odom:=false gui:=false use_rviz:=true
```

`slam:=true` 仅支持 legacy，且不能同时使用真值里程计。当前 `map → odom` 由 slam_toolbox 动态发布，并非静态 TF。

另开已加载工作区的终端保存二维地图：

```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/my_map \
  --ros-args -p use_sim_time:=true
```

Point-LIO 建图时启用 `pcd_save.pcd_save_en`，退出时将累计点云写入源码下 `src/pnx-localization/point_lio/PCD/scans.pcd`；该路径由编译时 `ROOT_DIR` 决定。点云保存条件、源路径可写性和退出日志需单独确认，二维地图保存成功不表示 PCD 已保存。更完整的导出、去动态与来源审计在 `tools/mapping/`，不属于上述最小建图流程。

### 4.3 实车

先配置 [MID360 网络与补偿](src/pnx-launch/launch_bringup/config/reality/mid360_user_config.json)、外参、机器人 TF、实车地图和先验。示例显式关闭内置机器人描述，适用于完整机器人系统已经提供 TF 的情况：

```bash
ros2 launch launch_bringup rm_navigation_reality_launch.py \
  world:=highbay2 navigation_mode:=minco slam:=false \
  prior_pcd_file:=/absolute/path/to/highbay2.pcd \
  use_robot_state_pub:=false
```

实车建图：

```bash
ros2 launch launch_bringup rm_navigation_reality_launch.py \
  slam:=true navigation_mode:=legacy use_robot_state_pub:=false
```

源码中 `use_robot_state_pub` 实际默认为 `true`；如需使用它，须先校准 `sentry_robot_description` 的固定模型。当前实车示例模型、仿真活动云台模型、驱动补偿各有独立参数，不能沿用旧 README 的统一安装偏移或 roll。当前驱动 JSON 为 `roll: 45.0`，这不是已完成的实车标定证据；避免在驱动与 TF 中重复补偿。仿真默认雷达相对 `gimbal_yaw` 为 `[0, 0.126, 0.130] m`、roll `-30°`，也不能直接复制到实车。

### 4.4 回环定位模式（localization_mode:=loop）

`localization_mode:=loop` 用已知出生位姿把后端位姿图的第一帧直接建在 map 系，之后靠 Scan Context 回环抑制漂移，不做先验地图配准。仿真和实车都适用。也可以不传该参数，在参数文件里把 `rm27_backend` 的 `constraint.mode` 设为 `loop`；启动日志会打印实际采用的模式及其来源：

```bash
# 仿真
ros2 launch rm_27_stimulation sim_with_nav.launch.py world:=RMUC2027 \
  use_ground_truth_odom:=false navigation_mode:=minco localization_mode:=loop
# 实车（params 中须已填写实测出生位姿）
ros2 launch launch_bringup rm_navigation_reality_launch.py \
  world:=highbay2 navigation_mode:=minco slam:=false localization_mode:=loop
```

前提：

- 所选参数文件或仿真 world profile 中 `rm27_backend` 的 `startup_pose.enabled: true`，并且 `startup_pose.map_from_base` 是 map←base_footprint 的实测出生位姿。否则 launch 直接报错。仿真 RMUC2027/RMUL2027 profile 已配置；实车 YAML 默认关闭，需要自行填写。
- 仍需要地图包：其中的 `map.pcd` 作为 MINCO/ROG 车辆层的 map 系固定背景，没有它 ROG 会拒绝规划。后端只核对源 PCD 和 `prior_map.transform`，不核对栅格，所以只改 PGM 不影响 loop 模式。地图包和出生位姿都由 §3.3 的 `refresh_relocalization_bundle.py` 一并检查，`[loop]` 行显示出生位姿是否已启用并位于栅格空闲区。

运行行为：

- 启动时取同刻 `camera_init→base_footprint` 换算锚点。要求前端为首个 epoch，且自启动以来移动不超过 `loop.anchor.max_startup_offset`（默认 1 m），否则不使用出生锚。
- 后端图异常断段时，在同一前端身份下沿用最后可信的 map←world 继续。
- 前端重置或重启时，如果车在重置前最后约 0.5 s 内静止（线速度 ≤ `loop.anchor.reset_max_speed` 0.05 m/s，角速度 ≤ `reset_max_angular_speed_deg` 5°/s），并且新 epoch 首帧距新原点 ≤ `reset_max_offset`（0.2 m）、与重置前末帧间隔 ≤ `reset_max_gap`（10 s），就按"车未移动"自动续接；重置期间要保持停车。
- 其他情况（行驶中或原地旋转时重置、前端连续性中断）转为 `LOST`，停发可信 TF，`fake_vel_transform` 停车；需在 RViz 用 `/initialpose` 按车辆实际位置重新锚定。行驶中失锚时，冻结位置会落后于实际位置（仿真中约 1 m），不能照着冻结位置点选。
- 单次回环修正使输出跳变超过 `loop.anchor.jump_translation`（0.5 m）或 `jump_rotation_deg`（10°）时，定位代次递增，下游须等新规划后才放行。

限制：锚点来自出生位姿或人工输入，**未经地图几何验证**，状态原因会标注 `not map-verified`。回环只能把车拉回到自己走过的历史，第一趟的漂移不会被修正。精度取决于出生位姿准确度和 Point-LIO 漂移，不能替代 `prior_map` 的全局定位。

## 5. 常用启动参数

以具体入口的 `--show-args` 为准，不是所有内部参数都由顶层转发：

```bash
ros2 launch rm_27_stimulation sim_with_nav.launch.py --show-args
ros2 launch launch_bringup rm_navigation_reality_launch.py --show-args
```

| 参数 | 当前默认 / 约束 |
| --- | --- |
| `world` | 仿真 `RMUC2027`；实车 `highbay` |
| `nav_world` | 仿真组合入口为 `auto`，从 `config/worlds.yaml` 解析导航地图 key |
| `slam` | `false`；启用时须为 legacy、Point-LIO |
| `navigation_mode` | `legacy` 或 `minco`，默认 `legacy` |
| `use_ground_truth_odom` | 仿真默认 `true`；Point-LIO 验证必须显式设为 `false` |
| `localization_mode` | Point-LIO 后端定位：默认 `auto`，使用所选参数文件（含仿真 world profile）中 `rm27_backend` 的 `constraint.mode`；也可显式传 `prior_map` 或 `loop`（见 4.4），显式值优先。显式 `loop` 须 `use_ground_truth_odom:=false`、`slam:=false` |
| `namespace` | 默认空，省略；当前拒绝非空值 |
| `use_sim_time` | 仿真 `true`，实车 `false` |
| `params_file` | 按 simulation/reality 及模式选择 `nav2_params.yaml` 或 `minco_params.yaml`；自定义 MINCO 文件须为完整 profile |
| `map` / `prior_pcd_file` | 导航入口按 world 选择默认路径；RMUC2027 世界使用 RMUC2027 栅格和 RMUC2027 点云。自定义文件直接传给导航入口；组合仿真入口没有同名通用转发参数 |
| `gui` / `use_rviz` | 组合仿真默认 `false` / `true`；无显示环境将两者均设为 `false` |
| `use_robot_state_pub` | 仅实车入口，源码默认 `true`；已有 TF 发布者时显式关闭 |
| `enable_legacy_terrain` | `auto`：legacy 开、MINCO 关 |
| `autostart` / `use_composition` / `use_respawn` | `true` / `false` / `false` |

四份导航配置位于 [config](src/pnx-launch/launch_bringup/config)。launch 还会应用场景 profile、Point-LIO 输入 profile 并生成临时 YAML；调试时检查最终传入节点的参数，而不只看原文件。

## 6. 开发、验证与当前限制

先阅读 [AGENTS.md](AGENTS.md)。常规包测试示例（已经构建并启用测试）：

```bash
colcon test --packages-select point_lio rm27_backend rog_map \
  minco_planner minco_controller fake_vel_transform \
  loam_interface sensor_scan_generation relocalization_manager \
  launch_bringup rm_27_stimulation rm27_rendering \
  --event-handlers console_direct+
colcon test-result --verbose
```

仿真/后端性能测试入口在 `tools/stimulation/benchmark_*.py`；使用独立 ROS domain 和输出目录，并记录地图、参数、定位模式、仿真时间及墙钟时间。

2026-11-05 文档审查在当前环境复跑：工具及 station submaps **169 项通过**；指定的启动/交接/渲染测试 **91 项通过、17 项失败**（全局重定位及其工具、交接测试此后已删除，这组数字仅作历史记录）。CAD 可选测试因系统 Python 缺少 `shapely` 未完成。17 项失败包含配置断言及碰撞结构不一致，不能一律视为可忽略的旧测试；本次仅更新文档，未调整运动参数或放宽断言。复现命令、影响及优先级见 [审查记录](docs/repository_review_2026-11-05.md)。本次未进行全新完整构建、Gazebo 导航验收或实车测试。

还需注意：

- 仿真 MINCO 的 `projection.vehicle_height` 当前为 `0.040 m`，与模型 `folded_vehicle_height=0.240 m` 不一致。净空测试也在失败；不能将现状当作整车低顶通行已验证。
- 后端与联合初始化的合成/仿真结果不替代实车验证；固定非零 LiDAR–IMU 外参路径还有已记录的坐标一致性风险。
- `tools/reality/start_nav.bash`、`tools/stimulation/start_nav_stimulation.bash` 保留机器绝对路径与宽泛进程清理；优先使用本文直接 launch 命令。
- 根 Dockerfile 从远端重新 clone 源码，并沿用 Humble；旧上游容器不代表当前 checkout。CI 也未覆盖当前完整启动和后端链。

## 7. 进一步阅读与许可

- [定位模块索引](src/pnx-localization/README.md)、[局部 GICP 管理器](src/pnx-localization/relocalization_manager/README.md)、[原子帧接口](src/pnx-localization/localization_interfaces/README.md)。
- [ROG/MINCO 架构](docs/rog_minco_navigation_architecture.md)、[调参与排障](docs/rog_minco_tuning_debug_guide.md)：包含历史章节，当前模式和参数以源码为准。
- [仿真包](src/pnx-stimulation/rm_27_stimulation/README.md)、[RMUL2027 场地](docs/rmul2027_simulation_world.md)、[云台控制](docs/simulation_gimbal_controls.md)。

根目录 [LICENSE](LICENSE) 为 Apache-2.0；各组件及数据仍遵循自身许可。尤其 Point-LIO 的联合初始化核心带有 [GPL-2.0-only 来源与许可](src/pnx-localization/point_lio/third_party/zlio_startup/README.md)，官方 CAD 派生数据有单独来源和使用条款，不能将整仓所有内容统一视为 Apache-2.0。感谢 PolarBear 导航、Nav2、Point-LIO、ROG-map、small_gicp、GTSAM、ZLIO 及相关上游项目。
