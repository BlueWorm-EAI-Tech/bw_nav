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

标准工作空间为 `~/bw_nav`，用户 `lanchong` 对应 `/home/lanchong/bw_nav`。在源码根目录以机器人运行用户执行以下命令。首次复制需要 `rsync`，使用运行用户直接复制。若已直接部署在标准目录，跳过第一步。

```bash
./install.sh --prepare-home
cd ~/bw_nav
./install.sh
```

`install.sh` 会依次完成：

1. 检查并安装 apt / Python / 第三方依赖
2. 发现雷达与主机 IP（可选择经 SDK 修改雷达 IP），写入 Livox 配置
3. 发现底盘串口并写入 udev 规则
4. 执行 `colcon build` 编译工作空间
5. 可选配置 DDS（fastdds / cyclonedds）

跨网段迁移雷达时，请使用专用有线网口。若网口使用 DHCP 或没有活动连接，安装脚本会临时启用静态连接，保留原 DHCP 配置。脚本在写入雷达前失败时会尝试恢复原连接。写入开始后若迁移中断，请保持连线并重新运行安装脚本。验证新地址上的雷达序列号后，脚本才会持久化有线配置。

已有工作空间可以运行 `./install.sh --dds-only` 单独切换 DDS，跳过硬件扫描和编译。交互确认后会按需安装所选 RMW 包并更新已有的 `~/.bashrc` 和 `~/.zshrc`。如需在当前 Bash 终端立即生效，使用 `source ./install.sh --dds-only`。与 `--check` 同用时只检查依赖。

### 从已有工作空间迁移

先停巡检、导航和建图，停止旧的建图用户服务。保留旧工作空间以便回退。在装好 ROS 和依赖的机器上，打开未加载旧工作空间的终端，在旧工作空间根目录执行以下命令。

```bash
./install.sh --prepare-home
cd ~/bw_nav
./install.sh --build-only
source install/setup.bash
ros2 pkg prefix bw_fastlio_nav2
test -w maps && test -w log
```

如果 `~/bw_nav` 已存在，先核对地图、点位、清单和离线依赖，保留最新数据。确认目录完整后跳过复制步骤。`--prepare-home` 拒绝覆盖已有的目标目录。它复制当前源码、离线依赖和地图，更新 `maps/map_sources_bwnav.json` 中指向旧地图目录的路径，跳过 Git 元数据、旧构建输出和日志。若地图使用外部软链接，迁移前请检查链接目标。后续更新应在新目录部署源码，保留 `maps/`。编译完成后包前缀应位于 `~/bw_nav/install` 下。

按下文重新安装建图用户服务，更新并重启任务代理。核对 `BW_MAP_SOURCE_DIR`、`BW_MAP_CLOUD_PATH` 和 ROS 参数，清除旧路径覆盖。空闲时在 Skynet 选择「获取地图」验证原图，无需重新扫描。回退时先停新服务，恢复旧启动入口和代理地图目录。新目录中保存的地图不会自动回写到旧目录。

`install.sh` 会显式使用 `Release` 和 `-DBUILD_TESTING=OFF`，跳过测试目标。
手动运行 `colcon build` 时，如需与安装脚本保持一致，请显式传入这两个参数。
需要构建测试时，显式开启：

```bash
MAKEFLAGS=-j3 colcon build --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

> 使用 bash 时，下文所有 `source install/setup.zsh` 请替换为 `source install/setup.bash`。

## 操作流程

### 1. 扫描并建图

先停止导航和其他建图进程。部署完成后，在工作空间根目录用一个终端执行：

```bash
bash mapping.sh
```

1. 保持机器人静止，等终端提示「已开始记录」。
2. 遥控机器人缓慢覆盖目标区域，尽量走闭环，避免急转。
3. **停车后按一次回车**，保持静止，等终端提示「建图完成」。扫描时按 `Ctrl+C` 会取消本次建图。

脚本自动加载 ROS 环境，默认打开 RViz，沿用当前 `ROS_DOMAIN_ID`。停车确认后，脚本执行全局 PGO，检查成功后关闭采集进程，再重建三维点云并生成 Nav2 导航和 BBS 重定位两套栅格。完成后可按下一节启动导航。

- 无显示器时用 `bash mapping.sh --no-rviz`。
- 三维点云的高度上限默认是 15 米。高厂房等场地需设得略高于最高扫描结构，例如 `bash mapping.sh --z-max 20`，以免裁掉重定位所需的高处特征。
- 如果 PGO 失败或 10 分钟内未返回，保持停车，按提示回车重试。此时不要关闭建图终端，否则会丢失内存中的位姿图。
- 建图完成后，终端会列出地图、扫描关键帧和日志的绝对路径。日志保存在 `maps/runs/<本次目录>/`，如有旧地图，脚本会将其备份到该目录下的 `previous/`。失败时保留本次数据，定期检查磁盘空间。
- 重新建图可能改变坐标原点。脚本不会转换已保存的点位或禁行区，使用前请核对。

#### 从 Skynet 巡检地图建图

首次部署需要更新 Skynet（含 Nginx）、机器人任务代理 `bw_task_agent` 和本工作空间。以下示例使用 Ubuntu 22.04 的用户服务，工作空间为 `~/bw_nav`，ROS 域为 0。自定义部署时同步调整服务的 `WorkingDirectory`、`ExecStart` 和代理的 `BW_MAP_SOURCE_DIR`，服务的 ROS 域应与雷达一致。不要同时运行导航。宿主程序不监听 TCP，不需要 SSH 密钥。

```bash
cd ~/bw_nav
test -r install/setup.bash && test -r map_build_host.py
mkdir -p ~/.config/systemd/user
cp bw-map-build.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now bw-map-build.service
sudo loginctl enable-linger "$USER"
systemctl --user status bw-map-build.service
test -S ~/bw_nav/maps/.mapping.sock
```

该服务只负责本机建图。任务代理需要看到同一份 `~/bw_nav/maps` 父目录，容器可只读挂载，使用相同 UID 连接 `.mapping.sock`。只挂载 `pgm_v2` 不可用。服务默认环境不读取交互式终端配置，需要的 ROS 网络参数请写入用户服务。更新服务文件后重新复制、执行 daemon-reload 并重启该服务。

在 Skynet 的「巡检地图」选择设备，点「构建地图」。确认停稳并停止巡检与导航后启动扫描，收到首帧后人工遥控。停车后点击「已停车，结束扫描」。对比 PNG 并选择放弃或确认保存。确认前新图仅在 `maps/runs/` 内，预览超时、未确认即断开代理或建图失败均不会主动发布。确认后替换本地目录，点「获取地图」才发布到 Skynet。点位及旧禁行区需按新图复核，不自动重启导航。检查日志用 `journalctl --user -u bw-map-build.service`。定期清理不需要的扫描和备份目录。

#### 导出建图预览图

建图完成后，脚本会自动生成 `maps/nav2/pgm_v2/map_preview.png` 并打印绝对路径。左图是 Nav2 导航栅格（CSF），右图是 BBS 重定位栅格。标题标明各自的像素尺寸和每格米数。通过 SSH 或使用 `--no-rviz` 时也会生成图片。

已有地图可在机器人工作空间运行 `bash mapping.sh --preview-only` 单独刷新 PNG，无需启动雷达或重新建图。若预览生成失败，脚本仍会保存已生成的导航地图。

在本地 PowerShell 中下载并打开图片（将示例中的账号、地址和路径替换为实际值）：

```powershell
scp lanchong@robot:/home/lanchong/bw_nav/maps/nav2/pgm_v2/map_preview.png .
if ($LASTEXITCODE -eq 0) { Start-Process .\map_preview.png }
```

#### 导航地图文件

导航默认读取下列文件。复制地图时请保留同一次建图的全部五个文件，每个 `.yaml` 和对应的 `.pgm` 放在同一目录。

| 用途 | 相对于工作空间根目录的路径 |
| --- | --- |
| 三维定位点云 | `maps/pgo_session/map_consistent.pcd` |
| Nav2 导航 | `maps/nav2/pgm_v2/mid360_pgo_csf.yaml` 和 `mid360_pgo_csf.pgm` |
| BBS 重定位 | `maps/nav2/pgm_v2/mid360_pgo_bbs.yaml` 和 `mid360_pgo_bbs.pgm` |

<details>
<summary>调试用：手动分步建图（使用脚本时跳过）</summary>

手动启动 PGO 会清空默认目录下的旧扫描，需保留时请先备份。

#### 启动建图

终端 1：

```bash
cd ~/bw_nav
source install/setup.zsh

ros2 launch bw_fastlio_nav2 mid360_pgo_mapping.launch.py \
  rviz:=true
```

使用遥控器缓慢移动机器人，尽量：

- 覆盖需要导航的全部区域
- 多走闭环，回到曾经经过的位置
- 闭环处缓慢通过，避免急转
- 结束时让机器人静止

#### 执行全局 PGO

保持终端 1 继续运行，另开终端 2：

```bash
cd ~/bw_nav
source install/setup.zsh

ros2 service call /pgo_batch_optimize std_srvs/srv/Trigger '{}'
```

确认返回 `success: true` 后，回到终端 1 按 `Ctrl+C` 停止建图。

#### 重建一致性三维地图

```bash
cd ~/bw_nav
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

#### 生成 Nav2 二维栅格

```bash
cd ~/bw_nav
mkdir -p maps/nav2
source install/setup.zsh
ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
```

</details>

### 2. 启动导航

确认建图已结束，在当前终端加载导航环境：

```bash
cd ~/bw_nav
source install/setup.zsh

# 按网络规划选择，避免与其它 ROS 2 节点重复（范围 0–232）
export ROS_DOMAIN_ID=42
```

> `ROS_DOMAIN_ID` 用于隔离同一网络中的 DDS 通信。如果与其它 ROS 2 节点（仿真环境、其他机器人、调试工具等）使用相同 ID，彼此的节点发现和话题流量会互相干扰，可能导致启动变慢、定位异常或导航性能下降。导航会写入 `~/.ros/bw_nav/nav_env.sh`。独立调试终端在加载工作空间后执行 `source ~/.ros/bw_nav/nav_env.sh`，`./points` 默认自动读取该文件。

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
| `chassis_backend` | `auto` | 沿用原串口方式。可显式选择 `serial`、`sdk` 或只接收反馈的 `none` |
| `start_serial` | `true` | 仅 `auto` 使用。设为 `false` 时对接同域的独立串口节点，仍可转发导航命令 |
| `nav_domain_id` | `default` | 串口沿用当前域，SDK 和观察模式自动选域。也可传 `auto` 或 0–232 |
| `teleop_domain_id` | `auto` | 按本机 SN 发现遥操作域，容器隔离时显式传入域号 |
| `sdk_serial_fallback` | `false` | 允许 SDK 启动时收不到有效反馈且确认串口空闲时尝试一次直连 |
| `sdk_startup_timeout` | `30.0` | 首次等待 SDK 反馈的秒数 |
| `feedback_bridge_rate` | `0.0` | 反馈桥频率上限，0 表示不限频。使能 SDK 时 0–2 Hz 按不限频处理 |
| `shutdown_mode` | `0` | 0 停车并请求下电，SDK 确认后释放控制权。1 只停车，不请求下电或释放 |
| `start_bw_bt` | `false` | 同时启动本仓库的双点巡检，已有独立巡检宿主时保持关闭 |
| `minco_esdf` | `true` | MINCO 模式下同时控制 ESDF 优化、地图和恢复动作 |
| `footprint_exclude_links` | 空 | 按逗号分隔的通配符排除导航和 RadarStopZone 凸包中的链接。默认保留全部碰撞几何，自过滤始终使用完整模型 |
| `foxglove_light` | `true` | 开启 Foxglove 时使用限频预览，设为 `false` 使用完整调试布局 |
| `foxglove_address` / `foxglove_port` | `127.0.0.1` / `8765` | 监听地址和端口 |
| `rviz` | `true` | 未启用 Foxglove 时，是否启动 RViz |
| `foxglove` | `false` | 设为 `true` 启动 Foxglove Bridge；此时该 launch 不启动 RViz |
| `urdf_model` | `std` | 按型号选择 URDF：`pro`、`std`，或 description 包中任意 `<名称>.urdf` 的 stem；仅当 `robot_urdf` 为空时生效，默认使用 STD 模型 |

底盘协议 `protocol_version`、机器人版本 `robot_version`、串口 `port_name`、波特率 `baud_rate` 和串口频率 `serial_frequency` 分别默认使用 `v3`、`2.0`、`/dev/bw_chassis`、`4000000` 和 `1000`，按上述配置启动时无需传入。

#### 接入遥操作与巡检

升级后重新编译 `bw_serial`、`bw_nav_domain_bridge`、`bw_bt`、`bw_fastlio_nav2` 及所有 `bw_serial/srv/SetCtrlSrc` 客户端。该服务增加来源、代际和请求编号。SDK 需要外部遥操作端提供相同接口和 V3 控制权仲裁，独立串口只处理本地直连请求。安装脚本已加入跨域桥依赖。

以下示例假设遥操作运行在域 0，机器人采用 Pro 2.0 整机 V3。先保持禁止运动并确认反馈、定位和碰撞轮廓。

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  chassis_backend:=sdk teleop_domain_id:=0 nav_domain_id:=auto \
  urdf_model:=pro enable_motion:=false start_bw_bt:=true
```

- SDK 只在使能运动且来源为空闲时主动请求一次控制权。遥操作接管、反馈失效或保护节点心跳过期时停止转发。旧目标取消后需重新下发指令。控制权信号不提供 DDS 身份认证，请使用可信的隔离网络。
- 需要完全避免本进程打开串口时选择 `none` 或关闭串口回退的 `sdk`。默认串口模式在 `enable_motion:=false` 时仍启动驱动以获取关节反馈。回退依赖 `fuser` 和足够的进程可见性，无法确定串口空闲时保持禁用。
- `start_bw_bt:=true` 只启动巡检服务。默认从 `maps/points.json` 解析 `p1`、`p2`、`standby`，可通过 `bw_bt_points_file`、`bw_bt_patrol_a`、`bw_bt_patrol_b`、`bw_bt_standby` 指定。业务域 `bw_bt_server_domain_id` 默认使用启动时发现的遥操作域，未发现时使用 0。业务域与导航域须不同。若串口沿用的默认域与业务域重复，将另选导航域，已有外部驱动时应提前显式分配好两个域。
- 同一 Linux 用户下，导航和建图共用 `~/.ros/bw_nav/navigation.lock`。手动启动 PGO、命令行建图和网页建图都会检查，单独刷新 PNG 可并行。其他用户或不同 HOME 的容器仍需自行协调设备占用。
- 远端部署前先运行 `python3 scripts/check_nav_integration.py`（需 NumPy、PyYAML），再在 ROS 2 Humble 环境编译并检查启动。现场核对实际速度缩放、急停、反馈断开、VR 接管、任务取消及停机行为。离线检查仅模拟 ROS 消息和启动动作。

### 3. 点位记录与导航

导航程序启动后，在工作空间根目录执行以下命令。设置 `POINTS_NAV_ENV` 可以指定导航环境文件，设为空字符串可跳过自动加载。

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
├── installer/                      # install.sh 依赖的雷达发现、迁移和配置模块
├── mapping.sh                      # 单终端扫描、优化和建图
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
        ├── bw_nav_domain_bridge    # 按 SN 转发 SDK 控制与反馈
        ├── bw_bt                   # 行为树任务执行
        └── bw_fastlio_nav2          # 建图、栅格生成、定位与 Nav2 启动
```
