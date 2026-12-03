# bw_nav

基于 FAST-LIO2 与 Nav2 的 MID-360 激光雷达移动机器人导航工作空间，覆盖建图、全局 PGO、一致性三维地图重建、Nav2 二维栅格生成、定位与自主导航的完整流程。

## 功能概览

- FAST-LIO2 激光惯性建图，Scan Context 回环检测 + GTSAM 位姿图优化
- PGO 优化后的一致性三维点云重建
- 三维点云到 Nav2 二维栅格（PGM）生成
- 基于 Nav2 的定位、路径规划与自主导航
- 命名点位记录与一键导航

## 环境要求

- Ubuntu 22.04
- ROS 2 Humble
- Livox MID-360 / MID-360S 激光雷达

## 快速开始

以下命令均在工作空间根目录执行（示例路径为 `~/nav`，请按实际部署路径调整）：

```bash
cd ~/nav
./install.sh
```

`install.sh` 会依次完成：

1. 检查并安装 apt / Python / 第三方依赖
2. 发现雷达与主机 IP，写入 Livox 配置
3. 发现底盘串口并写入 udev 规则
4. 执行 `colcon build` 编译工作空间
5. 可选配置 DDS（fastdds / cyclonedds）

> 使用 bash 时，下文所有 `source install/setup.zsh` 请替换为 `source install/setup.bash`。

### 迁移到另一台电脑

目标电脑同样使用 Ubuntu 22.04，并先安装 ROS 2 Humble。复制整个目录后，
在新目录执行 `./install.sh`，由脚本重新检查依赖、配置本机雷达和串口并编译。
需要先单独验证编译时，执行：

```bash
./install.sh --build-only
```

脚本检测工作空间路径、机器、架构和编译工具链。发现变化或旧缓存没有环境记录时，
会把 `build/`、`install/`、旧 `log/` 和 `.pytest_cache/` 移至 `.build-backups/`
后重新生成，保留本次安装日志；源码、地图和点位保留。同机需要强制清理时，
可执行 `./install.sh --build-only --clean`。
编译过程独立加载系统 Humble 环境，不继承终端中旧工作空间的 ROS 路径。
迁移后先完成安装编译，再执行 `source install/setup.bash` 或 `source install/setup.zsh`。
网络地址、USB 串口规则以及系统依赖需要在每台电脑上重新配置，不能仅靠复制目录生效。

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

PGO 现在按 FAST-LIO 的相同时间戳严格配对点云和里程计，丢帧时丢弃两侧无法匹配的消息，
避免错配。回环 ICP 的最大对应距离默认从 150 m 收紧为 3 m，可通过建图启动参数
`icp_max_correspondence_distance:=3.0` 调整；实际回环能否通过仍需在新采集时确认。

### 2. 执行全局 PGO

保持终端 1 继续运行，另开终端 2：

```bash
cd ~/nav
source install/setup.zsh

ros2 service call /pgo_batch_optimize std_srvs/srv/Trigger '{}'
```

确认返回 `success: true` 后，回到终端 1 按 `Ctrl+C` 停止建图。

服务会先处理已收到的匹配点云和待处理回环，将新增约束纳入图，再固定快照执行全局优化。
返回信息包含关键帧数量及时间戳无法匹配的消息丢弃数量；位姿和地图任一保存失败都会返回
`success: false`。等待返回期间保持机器人静止。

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

第三步默认在每帧自己的 body 坐标中剔除车体回波：X `[-0.50, 0.17]`、
Y `[-0.35, 0.35]`、Z `[-0.25, 0.25]` m，再变换到地图坐标融合。
旧关键帧也可通过重新执行第三、四步清理；原始 `Scans/` 不变。
新采集的点云同时使用 `src/FAST_LIO/config/mid360.yaml` 中
`publish.self_filter_en` 和 `publish.self_min_*` / `self_max_*` 过滤车体，
该过滤也会在 FAST-LIO 内部降采样、配准和地图更新前执行；
修改这些配置后需要重启 FAST-LIO。更换车体或雷达安装位置时应同步调整两处范围。
缺少任意位姿对应的关键帧时，重建会直接报错并保留原地图。
确认第三步输出 `Wrote: ...map_consistent.pcd` 后再执行第四步。
新生成全局 PGO 后，第三、四步必须重新执行，使定位的三维地图与显示、全局搜索使用的
二维地图来自同一批数据。默认流程会检查输出文件是否过期，发现旧地图时直接报错。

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
| `arm_hold_enabled` | 整机 V3 导航默认 `true`；配合 `enable_motion:=true` 持续保持双臂姿态，单底盘模式不生效 |
| `protocol_version` | 底盘协议版本，当前为 `v3` |
| `robot_version` | 机器人版本，当前为 `2.0` |
| `mantis_protocol_version` | 单底盘为 `v3_chassis`，整机为 `v3` |
| `port_name` | 整机底盘串口，udev 规则生成的 `/dev/bw_chassis` |
| `baud_rate` | 串口波特率 `4000000` |
| `serial_frequency` | 串口通信频率 `1000` |
| `start_serial` | 是否启动 `mantis_comm_node`，默认 `true`；串口节点已由其它 launch 启动，或只跑定位/Nav2 时设为 `false` |
| `rviz` | 是否启动 RViz |
| `fastdds_builtin_transports` | 点云链路默认 `DEFAULT`，启用共享内存及 UDP；可沿用环境变量 `FASTDDS_BUILTIN_TRANSPORTS`，或显式设为 `UDPv4` 排查问题。Nav2 进程保持 UDP，避免生命周期服务偶发卡住 |

RViz 的 RobotModel 使用 `/nav_robot/robot_description`，导航模型的关节状态使用
`/nav_robot/joint_states`，避免与另外启动的整机模型混用；TF 仍使用 `/tf`、`/tf_static`。

整机导航提交使能请求后，只发送一次固定的 14 关节目标。串口节点收到目标才上电，
使能的第一帧就带上目标角度和速度限制，随后锁存并持续下发，
等待目标、移动和到达后均保持这组下垂姿态。导航的串口节点会设置 `latch_arm_command=true`；
若使用 `start_serial:=false`，外部串口节点也需设置该参数。普通控制模式仍保留关节指令超时保护。
导航使能沿用已在本机验证的 `set_ctrl_src=1`，保持姿态不会额外添加控制位；
本机添加双臂控制位后出现过左臂失去支撑力，恢复 `1` 后恢复正常。
目标角度在 `src/bw_fastlio_nav2/config/navigation_arm_hold.yaml`，单位 rad；
`arm_velocity_limit_rad_s` 默认 `0.3`，限制向目标姿态运动的关节速度。
修改后重启导航生效，可用 `arm_hold_enabled:=false` 关闭。

### 6. 点位记录与导航

导航程序启动后，在设置了相同 `ROS_DOMAIN_ID` 的终端、工作空间根目录执行：

```bash
./points          # 记录当前位姿，按提示确认并输入点位名称
./points 厨房     # 前往已保存的点位
```

- 每次前往点位前，会先取消 Nav2 上正在执行的所有导航目标
- 规划或跟踪失败时默认停车等待 2 秒，再用同一目标重新规划。`./points` 默认等待结果，按 `Ctrl+C` 取消；需要总体时限可用 `./points --timeout 600 厨房`
- 点位保存在 `maps/points.json`
- 导航结果只写入 `log/points.log`

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `src/bw_bringup` | 系统启动与 bringup |
| `src/bw_fastlio_nav2` | FAST-LIO2 + Nav2 集成，建图/PGO/栅格生成 launch |
| `src/bw_interface` | 自定义消息与服务接口 |
| `src/bw_serial` | 底盘串口通信 |
| `src/bw_utils` | 通用工具库 |
| `src/bw_std_description` | 机器人 URDF 与网格模型 |
| `src/fastlio_lc_pgo` | Scan Context + GTSAM 回环检测与位姿图优化 |
| `install.sh` | 一键部署脚本 |
