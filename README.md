# bw_nav

基于 FAST-LIO2 与 Nav2 的 MID-360 激光雷达移动机器人导航工作空间，覆盖建图、全局 PGO、一致性三维地图重建、Nav2 二维栅格生成、定位与自主导航的完整流程。

## 功能概览

- FAST-LIO2 激光惯性建图，Scan Context 回环检测 + GTSAM 位姿图优化
- PGO 优化后的一致性三维点云重建
- 三维点云到 Nav2 二维栅格（PGM）生成
- 基于 Nav2 的定位、路径规划与自主导航
- 命名点位记录与一键导航
- [多边形禁行区](src/decision/bw_planning_zones/README.md)：独立 GUI 和 ROS 服务编辑，全局规划硬障碍，RViz 红色填充

## 环境要求

- Ubuntu 22.04
- ROS 2 Humble
- Livox MID-360 / MID-360S / MID-360L 激光雷达

## 快速开始

以下命令均在工作空间根目录执行（示例路径为 `~/nav`，请按实际部署路径调整）：

```bash
cd ~/nav
./install.sh
```

`install.sh` 会依次完成：

1. 检查并安装 apt / Python / 第三方依赖
2. 发现雷达与主机 IP（可选择经 SDK 修改雷达 IP），写入 Livox 配置
3. 发现底盘串口并写入 udev 规则
4. 执行 `colcon build` 编译工作空间
5. 可选配置 DDS（fastdds / cyclonedds）

MID-360L 可自动识别，也可显式运行 `./install.sh --lidar-model MID360L`。脚本会检查 Livox-SDK2 是否支持该型号，并在确认后更新该型号的配置和建图／导航启动入口。默认不修改雷达自身的 IP；若自动探测失败，可另传 `--lidar-ip` 和 `--host-ip`。

此生产分支不分发测试文件，CMake 不编译或注册测试目标。
手动构建可使用：

```bash
MAKEFLAGS=-j3 colcon build --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

MINCO 模式使用纯 C++ 轨迹优化和差速 MPC；模型自滤除、ROGMap/ESDF、
独立恢复速度仲裁、Pro 模型反馈及 Foxglove 碰撞轮廓见
[导航配置说明](src/decision/bw_fastlio_nav2/README.md)。

> 使用 bash 时，下文所有 `source install/setup.zsh` 请替换为 `source install/setup.bash`。

## 操作流程

### 1. 启动建图

终端 1：

```bash
cd ~/nav
source install/setup.zsh

ros2 launch bw_fastlio_nav2 mid360_pgo_mapping.launch.py \
  rviz:=true
```

使用遥控器缓慢移动机器人，尽量：

- 覆盖需要导航的全部区域
- 多走闭环，回到曾经经过的位置
- 闭环处缓慢通过，避免急转
- 结束时让机器人静止

### 2. 执行全局 PGO

保持终端 1 继续运行，另开终端 2：

```bash
cd ~/nav
source install/setup.zsh

ros2 service call /pgo_batch_optimize std_srvs/srv/Trigger '{}'
```

确认返回 `success: true` 后，回到终端 1 按 `Ctrl+C` 停止建图。

### 3. 重建一致性三维地图

```bash
cd ~/nav
source install/setup.zsh

ros2 run bw_fastlio_nav2 rebuild_pgo_consistent_map \
  --scans-directory maps/pgo_session/Scans \
  --poses maps/pgo_session/optimized_poses_batch.txt \
  --output maps/pgo_session/map_consistent.pcd \
  --voxel-size 0.05 \
  --min-observations 2 \
  --max-range 60
```

### 4. 生成 Nav2 二维栅格

```bash
cd ~/nav
mkdir -p maps/nav2
source install/setup.zsh
ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
```

默认参数已调好，一般直接 launch 即可。

### 5. 启动导航

停止上面的测试进程后：

```bash
cd ~/nav
source install/setup.zsh

# 按网络规划选择，避免与其它 ROS 2 节点重复（范围 0–232）
export ROS_DOMAIN_ID=42
```

> `ROS_DOMAIN_ID` 用于隔离同一网络中的 DDS 通信。如果与其它 ROS 2 节点（仿真环境、其他机器人、调试工具等）使用相同 ID，彼此的节点发现和话题流量会互相干扰，可能导致启动变慢、定位异常或导航性能下降。RViz、`./points` 等所有相关终端都需要设置相同的 `ROS_DOMAIN_ID`。

单底盘：

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=true protocol_version:=v3 robot_version:=2.0 \
  mantis_protocol_version:=v3_chassis \
  baud_rate:=4000000 serial_frequency:=1000 \
  start_serial:=true rviz:=true
```

整机：

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=true \
  protocol_version:=v3 \
  robot_version:=2.0 \
  mantis_protocol_version:=v3 \
  port_name:=/dev/bw_chassis \
  baud_rate:=4000000 \
  serial_frequency:=1000 \
  start_serial:=true \
  rviz:=true
```

主要参数：

| 参数 | 说明 |
| --- | --- |
| `enable_motion` | 是否允许底盘运动 |
| `controller_mode` | `rpp`（默认，原行为）或 `minco`（MINCO + MPC；重启导航后切换） |
| `protocol_version` | 底盘协议版本，当前为 `v3` |
| `robot_version` | 机器人版本，当前为 `2.0` |
| `mantis_protocol_version` | 单底盘为 `v3_chassis`，整机为 `v3` |
| `port_name` | 整机底盘串口，udev 规则生成的 `/dev/bw_chassis` |
| `baud_rate` | 串口波特率 `4000000` |
| `serial_frequency` | 串口通信频率 `1000` |
| `start_serial` | 是否启动 `mantis_comm_node`，默认 `true`；串口节点已由其它 launch 启动，或只跑定位/Nav2 时设为 `false` |
| `rviz` | 是否启动 RViz |

### V6 实车：RPP / MINCO 切换

沿用当前能运行的实车 launch 命令，地图、机器人序列号、串口等参数不变，只把 `controller_mode:=rpp` 换成 `controller_mode:=minco`。省略该参数仍走原 RPP。切换前取消目标并停稳，退出旧 launch 后再启动，不在任务执行中切换。

- `minco` 复用已有 Nav2 规划器、路径平滑器、定位与行为树，使用其路径生成有时间的 MINCO 曲线，由差速 MPC 跟踪。MINCO 跟踪器上限为 `0.20 m/s`、`0.55 rad/s`，只输出前进与转向；速度仍由 Nav2 经原 velocity smoother 和底盘 relay 下发。MINCO 模式不启动独立 `escape_node`；既有 Nav2 恢复动作仍会运行，跟踪器的速度上限不约束这些独立动作。
- 首次启动先保留默认 `enable_motion:=false`，确认定位就绪、`/controller_server` 已激活，且 `ros2 param get /controller_server FollowPath.plugin` 显示 `bw_minco_navigation/MincoController`。确认后只在空旷场地沿用原来的运动使能参数启动，发同起点、同终点、带一个缓弯的短目标；用平常的 RViz 或 `./points`，不需要另起仿真或测试节点。
- 实车首轮保留现有到点容差与底盘标定，不套用仿真的 5 cm / 5°。记录 Nav2 结果、是否有停车或恢复，以及 `/nav2_odom` 的实际速度；若规划拒绝、轨迹偏差过大或恢复反复触发，取消目标、停稳并用 `controller_mode:=rpp` 重启。首轮保持急停可用；本次接入未做实车验收。

### 6. 点位记录与导航

导航程序启动后，在设置了相同 `ROS_DOMAIN_ID` 的终端、工作空间根目录执行：

```bash
./points          # 记录当前位姿，按提示确认并输入点位名称
./points 厨房     # 前往已保存的点位
```

- 每次前往点位前，会先取消 Nav2 上正在执行的所有导航目标
- 点位保存在 `maps/points.json`
- 导航结果只写入 `log/points.log`

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `src/decision/bw_bringup` | 系统启动与 bringup |
| `src/decision/bw_fastlio_nav2` | FAST-LIO2 + Nav2 集成，建图/PGO/栅格生成 launch |
| `src/communication/bw_interface` | 自定义消息与服务接口 |
| `src/communication/bw_serial` | 底盘串口通信 |
| `src/communication/bw_utils` | 通用工具库 |
| `src/description/bw_std_description` | 机器人 URDF 与网格模型 |
| `src/perception/fastlio_lc_pgo` | Scan Context + GTSAM 回环检测与位姿图优化 |
| `install.sh` | 一键部署脚本 |

## Source groups

- `src/perception`: FAST-LIO, localization, PGO, registration and model self-filtering.
- `src/description`: Pro and STD robot model descriptions.
- `src/plugins`: native MINCO/MPC and ROGMap/ESDF with Nav2 recovery plugins.
- `src/communication`: serial and LiDAR device transport, message interfaces and shared utilities.
- `src/decision`: Nav2 orchestration, behavior trees, planning zones and system bringup.

ROS package names and package resource URIs are unchanged. Colcon discovers
packages recursively under `src`. Build in a fresh build/install overlay after
this path-only reorganization to avoid stale CMake source paths or symlinks.
