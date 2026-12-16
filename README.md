# bw_nav

基于 FAST-LIO2 与 Nav2 的 MID-360 激光雷达移动机器人导航工作空间，覆盖建图、全局 PGO、一致性三维地图重建、Nav2 二维栅格生成、定位与自主导航的完整流程。

## 功能概览

- FAST-LIO2 激光惯性建图，Scan Context 回环检测 + GTSAM 位姿图优化
- PGO 优化后的一致性三维点云重建
- 三维点云到 Nav2 二维栅格（PGM）生成
- 基于 Nav2 的定位、路径规划与自主导航
- 命名点位记录与一键导航
- [多边形禁行区](src/plugins/bw_planning_zones/README.md)：独立 GUI 和 ROS 服务编辑，作为全局规划硬障碍，RViz 红色填充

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
2. 发现雷达与主机 IP（可选择经 SDK 修改雷达 IP），写入 Livox 配置
3. 发现底盘串口并写入 udev 规则
4. 执行 `colcon build` 编译工作空间
5. 可选配置 DDS（fastdds / cyclonedds）

`install.sh` 会显式使用 `Release` 和 `-DBUILD_TESTING=OFF`，跳过测试目标。
手动运行 `colcon build` 时，如需与安装脚本保持一致，请显式传入这两个参数。
需要构建测试时，显式开启：

```bash
MAKEFLAGS=-j3 colcon build --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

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
  --max-range 60 \
  --z-min -0.60 \
  --z-max 15.0
```

> `--z-max` 必须覆盖导航场景中扫描结构的高度。默认值是 `2.50`，在高空间场地（厂房、大厅）会把天花板和高处结构裁掉；这些点在地图中没有对应，会使重定位失败。先确认现场最高结构高度，再把 `--z-max` 设为略高于它。

重建参数说明:

- 上述命令显式保留 `--z-min -0.60 --z-max 15.0` (与 159i7 验收基线高度范围一致); 其余 `--normal-voxel-size`、`--min-planarity`、`--max-incidence-deg` 等高级默认值见 `src/system/bw_fastlio_nav2/README.md`.
- 省略 `--z-min/--z-max` 时默认高度裁剪为 `[-0.60, 2.50]`. 在 159i7 现场实测该默认裁剪会丢弃 2.5 m 以上结构, 使重建点云 XY 范围从约 `[-47.7, 41.1] x [-28.0, 53.8]` 缩到约 `[-46.1, 23.4] x [-28.0, 37.0]`, 并导致 BBS/NDT 自动重定位失败.
- 不要直接覆盖 `maps/pgo_session/map_consistent.pcd`; 先输出到独立临时目录, 验证范围, 点数, 双图和重定位后再替换并备份旧图.
- 2026-12-15 曾使用 `--voxel-size 0.05 --min-observations 2 --max-range 60` (默认 z 裁剪) 重建出 60025 点地图, 因上述 XY/高度裁剪导致重定位失败, 已回滚到 66563 点旧图.

### 4. 生成 Nav2 二维栅格

```bash
cd ~/nav
mkdir -p maps/nav2
source install/setup.zsh
ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
```

默认参数已调好, 一般直接 launch 即可. launch 默认值:

- 地面对齐/障碍公共项: `--voxel-size 0.08 --cloth-resolution 0.2 --rigidness 3 --iterations 500 --classification-threshold 0.18 --time-step 0.65 --slope-smoothing false --min-height 0.25 --max-height 1.8 --ground-reference-radius 0.75 --ground-reference-neighbors 5 --outlier-radius 0.2 --outlier-min-neighbors 6 --resolution 0.05 --padding 1 --occupied-radius 0 --min-obstacle-neighbors 2 --wall-bridge-length 0.0 --unknown-value 127`.
- 导航图 (`mid360_pgo_csf`): `--obstacle-cluster-radius 0.10 --min-obstacle-component-cells 20 --free-radius 0.4 --free-mode raycast --free-max-range 40 --free-max-offset 4 --free-islands enclosed --seal-mode free`, 轨迹清障半径默认由 `std_v6_nav.urdf`/当前模型的包围足迹内切半径自动推导 (当前 `std_v6_nav.urdf` 为 `0.2310 m`; 可用 `robot_urdf:=` 或 `carve_trajectory_radius:=` 覆盖).
- BBS 重定位图 (`mid360_pgo_bbs`): `--min-obstacle-component-cells 1 --free-radius 0.08 --free-mode euclid --seal-mode off`.

雪糕桶/小目标调参记录 (实验参数, 必须配合保留 z 范围重新验证重定位):

- 为保留 60 cm 雪糕桶, 2026-12-15 曾使用以下覆盖参数调用 `pcd_to_nav2_map`:
  - `--voxel-size 0.05` (默认 `0.08`)
  - `--min-height 0.10` (默认 `0.25`)
  - `--outlier-min-neighbors 3` (默认 `6`)
  - 导航图 `--min-obstacle-component-cells 5` (默认 `20`), 其余导航参数保持上述默认 (`--classification-threshold 0.18 --obstacle-cluster-radius 0.10 --free-radius 0.4 --free-mode raycast --free-islands enclosed --seal-mode free --carve-trajectory-radius 0.2310 --poses maps/pgo_session/optimized_poses_batch.txt`)
  - BBS 图保持 `--min-obstacle-component-cells 1 --free-radius 0.08 --free-mode euclid --seal-mode off`
- 该次生成的栅格为 `1060 x 1178`, CSF 占据 `9947` 格, BBS 占据 `7202` 格; 但由于同时叠加了上面的默认 z 裁剪, BBS/NDT 重定位 fitness 恶化到 `49-54`, 已回滚并恢复旧双图. 如要复用该组雪糕桶参数, 必须先保留原 z 范围并重新验证自动重定位, 不要直接覆盖 `maps/nav2/pgm_v2/`.
- 始终先生成到独立 `output_dir` (例如 `output_dir:=maps/nav2/pgm_v2_cone_candidate`), 校验通过后再替换 `maps/nav2/pgm_v2/`.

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
  enable_motion:=true \
  urdf_model:=std \
  mantis_protocol_version:=v3_chassis \
  start_serial:=true rviz:=true foxglove:=true
```

整机：

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=true \
  urdf_model:=std \
  start_serial:=true \
  rviz:=true foxglove:=false
```
> `foxglove`设置为true时，启动导航会同时打开foxbridge，并会关闭rviz。

主要参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `enable_motion` | `false` | 是否允许底盘运动 |
| `controller_mode` | `minco` | 控制器选择：默认 `minco`（`bw_minco_navigation/MincoController`，同时启用 ESDF/ROGMap 与末端对位）；`rpp` 使用原 RPP 控制器；切换需重启导航 |
| `mantis_protocol_version` | `v3` | 整机使用默认值，单底盘显式指定 `v3_chassis` |
| `start_serial` | `true` | 是否启动 `mantis_comm_node`；串口节点已另行启动时设为 `false` |
| `rviz` | `true` | 未启用 Foxglove 时，是否启动 RViz |
| `foxglove` | `false` | 设为 `true` 启动 Foxglove Bridge；此时该 launch 不启动 RViz |
| `urdf_model` | `std` | 按型号选择 URDF：`pro`、`std`，或 description 包中任意 `<名称>.urdf` 的 stem；仅当 `robot_urdf` 为空时生效，默认使用 STD 模型 |

底盘协议 `protocol_version`、机器人版本 `robot_version`、串口 `port_name`、波特率 `baud_rate` 和串口频率 `serial_frequency` 分别默认使用 `v3`、`2.0`、`/dev/bw_chassis`、`4000000` 和 `1000`，按上述配置启动时无需传入。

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

```text
.
├── install.sh                      # 一键部署脚本
├── maps/                           # 本地地图与点位数据
└── src/
    ├── communication/              # 设备通讯与接口
    │   ├── bw_interface            # 自定义消息与服务
    │   ├── bw_serial               # 底盘串口通信
    │   ├── bw_utils                # 公共工具
    │   └── livox_ros_driver2       # Livox 雷达驱动
    ├── description/                # URDF 与网格模型
    │   ├── bw_pro_description      # Pro 模型
    │   └── bw_std_description      # STD 模型
    ├── perception/                 # 感知、建图与定位
    │   ├── FAST_LIO                # 激光惯性里程计与建图
    │   ├── fastlio_lc_pgo          # 回环检测与位姿图优化
    │   ├── lidar_localization_ros2 # 激光定位与重定位
    │   ├── ndt_omp_ros2            # 点云配准
    │   └── robot_self_filter       # 模型自滤除
    ├── plugins/                    # 导航插件与规划区管理
    │   ├── bw_minco_navigation     # MINCO 轨迹优化与差速 MPC
    │   ├── bw_planning_zones       # 规划区与禁行区管理
    │   └── esdf_rogmap             # ROGMap、ESDF 与导航恢复插件
    └── system/                     # 系统启动与导航编排
        ├── bw_bringup              # 系统启动
        ├── bw_bt                   # 行为树任务执行
        └── bw_fastlio_nav2          # 建图、栅格生成、定位与 Nav2 启动
```
