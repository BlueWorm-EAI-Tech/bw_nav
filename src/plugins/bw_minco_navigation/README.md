# 五次 MINCO + 差速 MPC

`bw_minco_navigation` 为 ROS 2 Humble 提供纯 C++ 的 Nav2 `FollowPath` 控制插件 `bw_minco_navigation/MincoController`。它在 `controller_server` 进程内接收现有 Nav2 的路径，异步生成带时间参数的五次 MINCO 局部轨迹，并用差速 MPC 跟踪。插件使用 Nav2 的 TF、局部代价地图和 goal checker，巡航输出车体系 `vx` 和 `wz`，只在末端位置修正阶段允许输出 `vy`。插件不直接发布底盘速度；速度指令仍经过现有的 Nav2 速度平滑和底盘转发链路。

## 末端对位

- 以原始 `base_footprint` 位姿到 Nav2 路径末点的平面距离判定。进入终端阶段（`FollowPath.terminal_enter_radius`，默认 `0.20 m`）后，先撤掉巡航指令，等平移降下来，再原地对正目标航向。
- 航向误差进入 `0.6 × yaw_goal_tolerance`，且实测角速度降至 `0.08 rad/s` 以内后，启用六步预测的全向位置修正。平移阶段只微调目标航向，不转向目标点连线；若航向误差再次超过验收容差，停止平移并重新对正。
- `FollowPath.terminal_radius` 默认 `0.40` m，最大 `0.40` m；`FollowPath.terminal_enter_radius` 默认 `0.20` m，且不能大于 `terminal_radius`。进入终端阶段后，超出 `terminal_radius` 或超时才会停止当前控制并由 Nav2 处理失败，不在圈外横移。末端合成平移速度不超过 `0.10 m/s`，旋转速度不超过 `0.30 rad/s`，并受配置和 Nav2 限速约束。足迹预测检查完整 `vx/vy/wz`。
- 正常巡航前向速度上限由 `FollowPath.max_linear_speed` 控制（插件默认 `0.20 m/s`，当前 `nav2_omni.yaml` 设为 `0.40 m/s`）；该值同时作为 MINCO 轨迹拟合的巡航速度，之前硬编码的 `0.17 m/s` 上限已移除。
- 末端控制使用 Nav2 路径末点及其时间戳（按 Humble GoalChecker 使用的变换方式）；验收仍以原始位姿同时满足位置和航向容差为准。诊断记录 `terminal_braking`、`terminal_heading`、`terminal_position` 阶段、`cmd_vy_mps` 和车体系位置误差。

插件用局部代价地图检查车体轮廓和候选运动，不替代全局规划或 Nav2 恢复行为。MINCO 模式不启动独立的逃逸节点；显式选择 RPP 时保持原有行为。

## MID360 Nav2 接入

MID360 启动命令默认使用 `controller_mode:=minco`；如需回退原控制器，追加 `controller_mode:=rpp`，切换需要重启导航。MINCO 专用的启动参数仍配置 Nav2 的 goal checker：

| 参数 | 默认值 |
| --- | --- |
| `minco_xy_goal_tolerance` | `0.05` m |
| `minco_yaw_goal_tolerance_deg` | `5`°（约 `0.08726646` rad） |
| `minco_smooth_pose` | `false`；启用后只平滑 MINCO 的平面控制反馈 |

MINCO 模式默认使用 5 cm / 5°。如需显式指定，追加 `minco_xy_goal_tolerance:=0.05 minco_yaw_goal_tolerance_deg:=5`；旧命令中的显式容差仍会覆盖新默认值。RPP 模式不使用这些覆盖值。启动及实车检查步骤见[工作区说明](<../../README.md>)。

追加 `minco_smooth_pose:=true` 可试用 C++ 自适应一阶平滑。小幅变化使用 0.22 s 时间常数，偏差增大时缩短至 0.035 s，输出与原始位姿最多相差 8 mm、约 0.8°。按 TF 时间戳更新；重规划、时间间隔异常或明显跳变时重新对齐原始位姿。不重新发布 TF，规划起点、碰撞检查、跟踪安全限值及 Nav2 到点验收仍使用原始数据。诊断增加 `pose_filter_enabled`、`pose_filter_xy_m` 和 `pose_filter_yaw_rad`。

## 可选 ESDF 优化

`FollowPath.esdf_enabled` 默认 `false`；MID360 的 MINCO 模式会开启。开启时局部代价地图需使用 `camera_init`。参数为 `esdf_timeout`（默认 `0.50` s）、`esdf_margin`（默认 `0.30` m，软优化目标）、`esdf_weight`（默认 `20.0`）和 `esdf_min_clearance`（默认 `0.20` m，轨迹中心线硬阈值）。

- 正常 MINCO 只订阅 `/esdf_work/field`（带符号厘米，±100），不等待 `/esdf_work/visibility` 或额外的里程计时间戳配对。输入仍要有有效的帧、几何和距离值，并检查消息评估时间和接收时间是否过期。Mapper 自己的采集和停发规则不变；脱困仍独立使用可见性图。
- 优化通过双线性距离/梯度、平滑间距代价和五次 Bézier 基函数，把距离梯度反向传播到现有 MINCO 内部路点。梯度迭代固定该初始解的分段时长；端点固定，原有走廊和动力学约束仍生效。全局引导路径只按滚动图的有效插值范围裁剪，不按可见性或净空提前裁剪。
- 拟合轨迹按不超过 50 ms 且行进不超过一格的间隔采样验收；距离查询无效或不大于硬阈值时拒绝。跟踪时每 200 ms 复检剩余参考轨迹，不另做 ESDF 指令运动弧检查；原局部 Costmap 每周期的整车足迹和运动弧检查不变。地图范围不足时，前缀末端停稳后继续跟踪原 Nav2 目标；缺少有效 ESDF 不降级为无 ESDF 拟合。

## 录包与诊断

从导航工作区根目录、在与导航相同的 ROS Domain / RMW 环境下运行 `scripts/record_minco_nav.sh`；`--check` 只检查录包环境，不开始录制。录包脚本保存 `controller_server` 和 `velocity_smoother` 的参数快照，并录制插件发布的路径 `/minco_guide`、带时间的参考轨迹 `/minco_reference`、控制指令 `/minco_command` 和诊断 `/minco_controller_diagnostics`（`diagnostic_msgs/msg/DiagnosticArray`）。

## 构建依赖

本包通过 `ament_cmake` 构建 Nav2 插件，使用 Eigen3 和系统线程库。原 Python 独立规划、控制演示与 Nav2 工作节点已移除，不再由本包安装或启动；本包也不再依赖 NumPy、SciPy 或 Python ROS 节点运行时。
