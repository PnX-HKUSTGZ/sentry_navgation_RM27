# 实车与仿真导航日志阅读指南

## 先看终端

按平时的入口启动导航。实车用 `rm_navigation_reality_launch.py`，仿真用 `sim_with_nav.launch.py` 或 `rm_navigation_simulation_launch.py`。启动时的 `Navigation logs: …/navigation-xxxxxxxx` 是本次运行目录。每次启动使用独立目录。导航主体启动前如果驱动或 Gazebo 退出，也可以从这里查进程记录。

在平时启动导航的终端前台运行 `ros2 launch`，按 `Ctrl+C` 停止。原有节点的启动、地图更新、规划、控制与告警都输出到同一个终端。MINCO 默认按原配置每秒汇报地图更新，规划和控制在有对应样本时按各自原周期汇报。

在滚动输出中找 **`[NAV]`**。这行每秒显示一次当前定位、规划、底盘输入检查和控制器决定。定位和规划切换时立即显示原因，同一种切换在 3 秒内反复出现时合并提示。定位状态名相同而可信标志变化时，详细变化写入事件文件。若底盘在两行摘要之间短暂拦停，下一行会显示拦停原因和次数。

下面这行来自 RMUC2027 的一次 Point-LIO、先验地图和 MINCO 导航仿真。

```text
[NAV] +146.2s LOC=NORMAL | PLAN=FOLLOW_TRAJ | GATE=READY | MPC=TRACKING
```

在 `prior_map` 模式下，**`LOC` 就是东大定位后端 `rm27_backend::LocalizationStateMachine` 的状态**。这一刻后端报告 `NORMAL`。**`PLAN` 是 MINCO 规划状态机**，当前在跟踪轨迹。`GATE=READY` 表示底盘输入检查通过，`MPC=TRACKING` 表示控制器正在输出跟踪指令。要查车为什么停，先看 `PLAN` 是否已接到目标，再看 `GATE` 和 `MPC` 给出的原因。

| 定位状态 `LOC` | 含义 | 规划状态 `PLAN` | 含义 |
| --- | --- | --- | --- |
| 青色 `INITIALIZING` | 等待定位锚点 | 青色 `INIT` | 规划器初始化 |
| 绿色 `NORMAL` | 当前模式下定位跟踪正常 | 蓝色 `WAIT_GOAL` | 等待导航目标 |
| 黄色 `OBS_DEGRADED` | 观测退化，已有定位仍可传播 | 黄色 `GENERATE_TRAJ` | 正在生成或重新规划轨迹 |
| 品红 `SUSPECT` | 跟踪假设可疑，进入恢复检查 | 绿色 `FOLLOW_TRAJ` | 已有轨迹，正在跟踪或沿途重规划 |
| 红色 `LOST` | 当前定位失去可信依据 | 品红 `RECOVERING` | 规划器在执行恢复流程 |

- **定位来源**　`prior_map` 使用先验地图验证。`loop` 下的 `NORMAL` 表示出生位姿锚定后的连续跟踪，摘要会提示 `loop/unverified-anchor`。看全局输出是否可用，还要核对 `trusted`、`tf` 和 `pose_stamp_ns`。GT 和 SLAM 分别显示 `GROUND_TRUTH` 和 `SLAM`。
- **规划模式**　MINCO 显示上表五态。legacy 显示 `LEGACY` 及观察到的 Nav2 规划器生命周期，目标接收、取消、成功和失败也进入事件记录。
- **底盘输入检查**　`GATE=BLOCKED` 的原因包括 `WAIT_STATUS`（等首条定位状态）、`STATUS_TIMEOUT`（心跳断流）、`POSE_STAMP_INVALID`（位姿时间超出允许窗口）、`WAIT_NEW_PLAN`（等待恢复后的规划）、`ODOMETRY_STALE` 和 `TERRAIN_STALE`。`READY` 只说明当前启用的这些检查通过。
- **控制决定**　`MPC=BLOCKED` 时查同一会话的 `reason`，例如 `BLOCK_COMMAND`、`GOAL_REACHED` 或 `QP_FAILED`。`TRACKING` 表示控制器已接受输入并产生本次跟踪输出。实际车速还取决于速度命令和下游执行。
- **观测状态**　`WAITING` 表示监视器还没收到该来源的状态。`STALE` 提示已观察到的定位心跳超过 2 秒未到，或相应事件发布者已从 ROS 图中消失。这是监视器的显示门限；底盘执行自身配置的超时检查。颜色用于交互终端，设置 `NO_COLOR=1` 可关闭。

## 打开这一趟的记录

最可靠的办法是复制本次启动打印的目录。也可以在同一用户、同一套 ROS 日志环境下查找最近一次运行。在另一个终端执行：

```bash
log_root="${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}"
run_file=$(find "$log_root" -type f -path '*/navigation-*/run.json' -printf '%T@ %p\n' | sort -nr | head -1 | cut -d' ' -f2-)
run_dir=$(dirname "$run_file")
cat "$run_dir/run.json"
tail -n 12 -F "$run_dir/events.jsonl"
```

在这个查看日志的终端按 `Ctrl+C` 可结束 `tail` 并继续复盘。并行启动或在同一台机上跑多场实验时，以 `run_id`、`deployment`、`world` 和 `ros_domain` 确认场次。若导航主体启动前已退出，`run.json` 的 `stage` 为 `starting`，先读 `processes.jsonl` 和 `raw.log`。

| 文件 | 什么时候看 |
| --- | --- |
| `events.jsonl` | 首选。按发生顺序查看 `LOC`、`PLAN`、`GATE`、`MPC`，以及 `goal`、`lifecycle`、`diagnostic`、`source` 事件。定位状态同名但发生重置、代次变化、可信度变化或 TF 冻结，也会留痕。 |
| `metrics.jsonl` | 默认每约 5 秒汇总有新样本的诊断。看窗口样本数、最差等级、最后一帧的完整字段和 `ranges` 中的最小/最大值。实车重点查 LiDAR、IMU 的接收频率、源时间、最后接收距今多久，再查有效点、队列和丢帧计数。 |
| `*planner*.csv`、`*summary.csv` | MINCO 默认保存每次有记录的规划尝试及 ROG 周期摘要。查规划失败原因、优化耗时、更新频率、栅格数量。MPC 每周期和 ROG 详细 CSV 由各自的 `detailed_csv_enable` 开启，适合短时精查。 |
| `raw.log`、`processes.jsonl` | 查驱动信息、异常堆栈和节点退出。先看有无 `shutdown`，再看各进程退出码，可区分人为 Ctrl-C 与运行中掉线。 |
| `run.json`、`resources.json` | 查两种模式、部署、时间源、地图路径、地图和先验文件哈希。资源读取失败会留下错误。实车还记录驱动配置文件的哈希。源码检出的提交号和工作树修改标志可用时记录，现场二进制的构建版本仍以其构建记录为准。 |
| `livox.yaml`、`navigation.yaml`、`localization.yaml`、`backend-overrides.yaml`、`slam.yaml` | 按实际启动分支产生。它们是 launch 解析后的参数文件；后端的显式覆盖另存一份。检查默认值、world profile 或临时 YAML 引起的差异时看这里。 |

事件的 `wall_ns` 可与终端和进程记录对时，`steady_ns` 可用于计算同一台机器上两次接收之间的间隔。`stamp_ns` 是事件源给出的 ROS 时间，`pose_stamp_ns` 是对应位姿的源时间。仿真中 ROS 时间可以暂停或回退。查 `clock` 事件可见 `WAIT_CLOCK`、`ADVANCING`、`STALLED`（约 2 秒墙钟未前进）及 `BACKWARD`（含回退量）。`observed_state_age_s` 以监视器的接收时刻计算，启动时集中收到的历史事件应优先用源时间分析。

## 复盘一次停车

1. 在 `events.jsonl` 找到第一条 `GATE` 或 `MPC` 的 `BLOCKED`，记下时间和原因。
2. 向前看同一时段的 `LOC`、`PLAN` 与目标事件。定位用 `instance_id / epoch / segment / generation` 辨别重置和换段；MINCO 用 `session` 关联规划与控制。Nav2 的 `goal_id` 是独立的动作 UUID。
3. 向后找恢复。典型记录依次为 `GATE BLOCKED / STATUS_TIMEOUT`、`GATE BLOCKED / WAIT_NEW_PLAN`、`GATE READY / INPUTS_READY`。从第一条到第三条的单调时间差就是本次输入检查阻塞的观测时长。再看 MPC 是否回到 `TRACKING`。
4. 若一直停在初始化，可查 `point_lio/initialization` 的原因。例如 RMUL2027 仿真运行中曾同时出现 `LOC=INITIALIZING`、`PLAN=INIT` 和 `GATE=BLOCKED`，同一时段 Point-LIO 报告初始化几何支撑不足。若输入诊断显示 `no arrivals in window`，则先沿对应传感器或仿真桥检查。

另一种停车发生在目标已经接收之后。一次隧道仿真中，目标进入 `EXECUTING`，底盘显示 `GATE=READY`，但规划在 `GENERATE_TRAJ` 和 `RECOVERING` 之间反复切换。事件中的 `ESCAPE_SAFETY_REJECTED` 表明恢复轨迹未通过安全检查。在本次运行的规划 CSV 中按 `stamp_ros`（秒）对齐事件的 `stamp_ns`（纳秒），可以查到相邻规划尝试的 `failure_reason`。终端会合并重复提示，逐次切换仍可在事件文件中按 `sequence` 追踪。

## 查定位状态是否切换过

先用上面的 `run_dir` 选中场次，再执行以下命令。参数 `LOC` 只列出定位状态名发生变化的记录，改成 `PLAN` 可看规划状态机。省略这个参数可按接收时间查看所有状态、目标和消息源事件，包括状态同名但可信度改变的记录。命令会按时间顺序读取保留的全部分卷，只需要 Python 3。

```bash
python3 - "$run_dir" LOC <<'PY'
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
machine = sys.argv[2] if len(sys.argv) > 2 else None
start = json.loads((run / "run.json").read_text())["start_steady_ns"]
for name in ("events.jsonl.2", "events.jsonl.1", "events.jsonl"):
    path = run / name
    if path.exists():
        with path.open() as stream:
            for line in stream:
                e = json.loads(line)
                if e["event"] not in ("state", "goal", "source"):
                    continue
                if machine and (e["event"] != "state" or e.get("machine") != machine
                                or e["previous"] == e["state"]):
                    continue
                dt = (e["steady_ns"] - start) / 1e9
                print(f'{dt:8.3f}s', e.get("machine", e["event"]), e.get("previous", ""),
                      "→", e.get("state", e.get("available")), e.get("reason", ""),
                      e.get("session", e.get("goal_id", "")))
PY
```

上面 RMUC2027 场次的 `LOC` 查询结果如下，时间从本次启动开始计算。

```text
   7.387s LOC WAITING → INITIALIZING waiting for first verified map anchor
  11.540s LOC INITIALIZING → LOST manual recovery requested
  12.042s LOC LOST → NORMAL validated initial pose
```

第一行表示监视器首次收到后端状态。随后后端收到配置的启动位姿，通过恢复接口进入 `LOST`，验证成功后进入 `NORMAL`。这场记录里，此后直到停止都保持 `NORMAL`。约第 23.6 秒和第 24.4 秒，事件文件另有 `NORMAL → NORMAL`，其 `global_trusted` 短暂变为 `false` 后恢复。判断状态切换看 `previous` 与 `state`，判断全局定位是否可信或 TF 是否发布则分别看 `global_trusted` 和 `tf_published`。

`raw.log`、`events.jsonl`、`metrics.jsonl` 每卷约 8 MiB，`processes.jsonl` 每卷约 2 MiB。各保留当前文件及最近两卷，`.2` 最早。CSV、可选 Point-LIO 调试文件和 ROS 自带日志独立存放；长时间采集时留意磁盘空间。需要复盘时复制整个运行目录。若要离线重放原始传感器数据，还需在采集时单独录制 rosbag。

## 在线核对消息源

在另一个终端加载同一工作区并使用相同的 `ROS_DOMAIN_ID`。定位心跳给出最新快照。规划、控制和底盘话题使用可靠、瞬态本地 QoS，每个发布者保留最近 64 条变化。订阅刚建立时可能先收到历史记录，可用 `sequence` 和时间戳辨别。

```bash
ros2 topic echo --once /rm27_backend/localization_status
ros2 topic echo --qos-durability transient_local /rm27_backend/localization_events
ros2 topic echo --qos-durability transient_local /planner_server/fsm_state
ros2 topic echo --qos-durability transient_local /fake_vel_transform/input_gate
ros2 topic echo --qos-durability transient_local /controller_server/mpc_state
```

GT 或 SLAM 模式直接看 `[NAV]` 中的来源。只有启用 Point-LIO 后端的模式才发布后端定位状态；只有 MINCO 才发布规划 FSM 和 MPC 事件。
