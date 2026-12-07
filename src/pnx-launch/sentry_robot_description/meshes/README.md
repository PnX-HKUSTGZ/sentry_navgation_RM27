# RM27 哨兵车体网格

本目录文件逐字节复制自 `src/pnx-stimulation/rm_27_stimulation/meshes/`，供实车 `robot_state_publisher` 与 RViz 使用，不依赖仿真包。

- `rm27_sentry_visual/`：只保留 `sentry_robot.urdf.xacro` 引用的 6 个 STL 及原始导入元数据（`import_metadata.json`、`articulated_metadata.json`，含源压缩包名与 SHA-256）。
- `rm27_sentry_collision/`：全部碰撞凸包与 `geometry.json` 校验结果。

许可与来源以源包及上述元数据为准。更新网格时须同步两处，并重新运行仿真包的几何校验工具。
