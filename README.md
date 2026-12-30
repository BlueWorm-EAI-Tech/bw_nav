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
2. 发现雷达，确认有线地址后自动同步 Livox 配置和驱动引用
3. 配置安装用户的串口访问权限并按需写入 udev 规则
4. 执行 `colcon build` 编译工作空间
5. 可选配置 DDS（fastdds / cyclonedds）

交互安装时，即使 Wi-Fi 没有冲突，脚本也会建议将雷达设为 `192.168.110.145`，专用有线主机设为 `192.168.110.1/24`。地址已匹配就跳过迁移，仅主机地址有差异时不会重启雷达。目标网段与其他接口或路由冲突时会显示备选方案。确认前请核对接口和地址。选择 N 可保留原地址或手动指定。使用 `--lidar-ip`、`--host-ip`、`-y` 或没有交互终端时不自动套用这组默认地址。

步骤 4 根据已确认的地址和型号自动同步对应的 JSON、导航和建图 launch 文件，不再逐项询问。型号未知时可手动输入或用 `--lidar-model` 指定。未确定型号时保留原配置。一致的文件不写入也不备份。变更前创建 `.bak`，已有备份时追加时间戳。写入后回读校验，失败时尝试恢复本轮已改文件并停止部署。可用 `--dry-run` 预览。

完整安装会将实际安装用户加入 `dialout` 组，授予该组管理的串口访问权限。通过 sudo 启动时使用原调用用户，直接以 root 启动则跳过。新加入后请重新登录。仅检查、演练、单独编译或仅配置 DDS 不会修改用户组。

### Skynet 导航管理与开机自启

在 Ubuntu 宿主机上，以运行机器人的普通用户配置一次。先确认旧的巡检、建图和导航都已停止，核对地图目录中是否存在未完成的 `switch.json`。宿主启动时会优先恢复未完成的切图，可能重启原导航服务，不要手动删除事务文件。容器内的任务代理也使用宿主机的导航管理服务。

首次安装完成后，执行 `make menu` 选择 **5** 立即启动巡检宿主。需要开机自启时另选 **10**。已有部署更新源码后，执行以下命令。

```bash
cd ~/bw_nav
./install.sh --build-only
make menu
```

第 10 项等同于 `make autostart-enable`。它检查安装文件和 ROS 域，注册两个用户服务，只给 `bw-patrol-host.service` 添加开机自启。需要时会通过 sudo 启用当前用户的 Linger，保证无人登录也能启动。请勿使用 `sudo make`。配置成功后下次开机生效，当前进程保持原状。

- `bw-patrol-host.service` 常驻，接收地图和巡检命令。进程退出后 systemd 等待 5 秒重新启动，手动停止仍然有效。请勿再单独运行 `patrol_v2.launch.py`。
- `bw-patrol-navigation.service` 按需启动雷达、定位和 Nav2。正常空闲时不会随开机启动。通过 Skynet 下发地图或选择「启动 / 重新定位」时仍会进行安全检查。模板默认关闭运动许可。
- `bw-map-build.service` 按下文单独配置。菜单不会修改建图自启或遥操作服务。

| 菜单 | 命令 | 用途 |
| --- | --- | --- |
| 1 | `make nav-check` | 检查工作空间、域配置和服务模板 |
| 2 | `make autostart-status` | 查看 Linger、服务文件、运行状态和重启次数 |
| 3 | `make nav-nodes` | 分别查看控制域和导航域的节点 |
| 4 | `make nav-logs` | 查看本次开机最近 100 条导航服务日志 |
| 5 | `make host-start` | 注册服务并立即启动巡检宿主，保留自启设置 |
| 6 | `make host-stop` | 实际导航停止后，停止巡检宿主 |
| 7 | `make host-restart` | 实际导航停止后，重启巡检宿主 |
| 10 | `make autostart-enable` | 启用导航管理开机自启 |
| 11 | `make autostart-disable` | 移除开机自启，保留用户服务、当前进程和 Linger，任务代理仍可按需启动 |
| 12 | `make nav-migrate` | 备份已识别的旧版导航服务副本并链接新模板 |
| 20 | `make nav-start` | 启用当前地图，已健康时直接确认 |
| 21 | `make nav-stop` | 停止实际导航，保留地图与宿主 |
| 22 | `make nav-restart` | 强制重新加载当前地图并定位 |
| 23 | `make nav-health` | 查看定位、禁行区、规划服务和运动防护状态 |

**现场操作**。先用第 5 项启动宿主。首次使用须通过 Skynet 下发地图。第 20～22 项通过控制域向本机 SN 对应的宿主发送请求，仅操作 `navigation.json` 记录的当前地图。菜单等待宿主回执，最长 240 秒。操作前结束巡检和建图，保持整机静止并退出遥操作。冷启动需要持续的整机待机反馈。启动和重启沿用建图互斥、地图校验与失败回滚流程。第 23 项单独报告运动防护状态，定位成功不代表允许运动。

**旧版迁移**。升级前先通过原有入口停止实际导航。若第 1 项提示已知旧版，确认没有巡检和切图任务，用第 6 项停止运行中的宿主，再依次选择 **12 → 1 → 5**。第 12 项仅接受与已知旧模板完全一致的普通文件，备份在原目录的 `bw-patrol-navigation.service.bak-*`，保留环境文件和自启设置。自定义副本需要手动合并。若更新前宿主已经在运行，必须停止后重新启动或用第 7 项重启，才能提供菜单所需的 `maps/navigation/status` 状态话题。

**重启后验收**。第 2 项应显示 `Linger=yes` 和管理服务 `ActiveState=active`。第 3 项按 `install/bw_bt/share/bw_bt/config/bw_bt_v2.yaml` 检查两个域。若节点缺失或重启次数持续增加，用第 4 项检查 Wi-Fi 网卡、设备 SN、ROS 环境和宿主重复启动情况，并核对任务代理所在控制域。

### 多机器人通信隔离

在每台机器人上运行 `make nav-nodes`。以 `BW_H5CH88T2` 为例，管理服务常驻时应看到以下节点。

| 默认域 | 节点 | 通信范围 |
| --- | --- | --- |
| 控制域 0 | `/BW_H5CH88T2/bw_patrol_bridge` | 继承控制侧 DDS 配置，多机共用时通过唯一 SN 区分设备 |
| 导航域 42 | `/BW_H5CH88T2/bw_patrol_host` | 仅本机，其他机器人可使用相同域号 |

导航和建图进程在 ROS 2 Humble 下使用 `ROS_LOCALHOST_ONLY=1`，支持 Cyclone DDS 和 Fast DDS。请勿将此开关写进全局终端配置。底盘管理、控制保护和巡检节点带 SN，跨域桥只转发指定设备的接口。Nav2、雷达、TF 仍使用原有接口。独立运行的驱动也必须在本机、相同域和相同回环配置下运行。此设置仅约束 ROS DDS，不限制雷达原生 UDP、Foxglove 或其他网络服务，也不提供身份认证。

**升级旧服务**。停车并确认没有巡检、建图或待恢复的切图事务后，停止旧服务，执行 `./install.sh --build-only` 和 `make nav-check`。用 `systemctl --user cat bw-patrol-navigation.service bw-map-build.service` 核对实际加载的模板。若使用旧副本，先备份并合并现场参数，更新导航启动命令及建图域号，再运行 `systemctl --user daemon-reload`。已启用自启的服务可在下次开机生效。不要为验收开启底盘运动。

**双机验收**。在同一网络的两台机器上分别检查双域节点。控制域按现场网络配置发现设备，导航域应只有本机的管理节点。分别在导航和建图阶段核对 `/map`、`/tf`、`/navigate_to_pose` 和 `/livox/lidar` 的发布者或服务端。在另一台机器人启动或停止相应服务时，本机不应出现或失去对应端点。同一台机器的建图与导航仍然互斥。

标准目录为 `~/bw_nav`。已由代理注册的模板链接可直接复用。注册时遇到同名自定义服务、旧版副本或已单独自启的实际导航，工具会拒绝覆盖。用 `systemctl --user cat bw-patrol-host.service bw-patrol-navigation.service` 核对，备份旧文件后将现场参数迁移到 `~/.config/bw-patrol-navigation.env`，确认使用当前模板后再启用。自定义路径和驱动参数见[多点巡检宿主接入和恢复](src/system/bw_bt/PATROL_V2.md)。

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

脚本自动加载 ROS 环境，默认打开 RViz。建图仅使用本机 DDS，未指定 `ROS_DOMAIN_ID` 时使用 42。停车确认后，脚本执行全局 PGO，检查成功后关闭采集进程，再重建三维点云并生成 Nav2 导航和 BBS 重定位两套栅格。完成后可按下一节启动导航。

- 无显示器时用 `bash mapping.sh --no-rviz`。
- 三维点云的高度上限默认是 15 米。高厂房等场地需设得略高于最高扫描结构，例如 `bash mapping.sh --z-max 20`，以免裁掉重定位所需的高处特征。
- 如果 PGO 失败或 10 分钟内未返回，保持停车，按提示回车重试。此时不要关闭建图终端，否则会丢失内存中的位姿图。
- 建图完成后，终端会列出地图、扫描关键帧和日志的绝对路径。日志保存在 `maps/runs/<本次目录>/`，如有旧地图，脚本会将其备份到该目录下的 `previous/`。失败时保留本次数据，定期检查磁盘空间。
- 重新建图可能改变坐标原点。脚本不会转换已保存的点位或禁行区，使用前请核对。

#### 从 Skynet 巡检地图建图

首次部署需要更新 Skynet（含 Nginx）、机器人任务代理 `bw_task_agent` 和本工作空间。以下示例使用 Ubuntu 22.04 的用户服务，工作空间为 `~/bw_nav`，本机建图域为 42。自定义部署时同步调整服务的 `WorkingDirectory`、`ExecStart` 和代理的 `BW_MAP_SOURCE_DIR`，服务的 ROS 域应与雷达一致。不要同时运行导航。宿主程序不监听 TCP，不需要 SSH 密钥。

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

扫描前和确认保存前，服务通过 `bw_utils.get_robot_sn()` 读取本机 SN，检查同一 ROS 域内的导航与建图节点。只有顶层命名空间符合 `BW_` 加 8 位大写字母或数字、且与本机 SN 不同的节点才会被排除。例如本机为 `BW_H5CH88T2` 时，`/BW_A1234567/map_server` 不会阻止建图，`/BW_H5CH88T2/map_server`、`/map_server` 和 `/nav/map_server` 仍会触发保护。无法确认本机 SN 时，检查同域全部节点。

若发现冲突，网页会显示检查阶段、`ROS_DOMAIN_ID`、本机 SN 和命中的节点全名。列表较长时，用 `journalctl --user -u bw-map-build.service -n 50 --no-pager` 查看完整列表和时间。

**扫描中断网**。已开始扫描时，任务代理会在等待 Skynet 响应期间每 5 秒轮询本机，建图进程继续工作。失去控制链路时请安全停车。网络恢复后，用发起账号打开原设备的建图窗口，确认仍在扫描，再点「已停车，结束扫描」。不要重启代理或建图服务，也不要重新发起任务。

本机连接与云端分别计时。本机连接关闭或 90 秒没有代理指令时，宿主回收进程。云端已认领任务允许连续断联 20 分钟，整次任务仍限 1 小时，预览确认仍限 15 分钟。该能力需要同步更新 `bw_task_agent` 和 Skynet，更新前先完成当前建图。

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

建图完成后，按[绘制禁行区、记录点位与验证导航路线](NAVIGATION_GUIDE.md)先离线画区，再启动定位、记录点位并分段试跑。

<details>
<summary>调试用：手动分步建图（使用脚本时跳过）</summary>

手动启动 PGO 会清空默认目录下的旧扫描，需保留时请先备份。

#### 启动建图

终端 1：

```bash
cd ~/bw_nav
source install/setup.zsh

ROS_DOMAIN_ID=42 python3 -m bw_utils.dds_scope ros2 launch bw_fastlio_nav2 mid360_pgo_mapping.launch.py \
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

ROS_DOMAIN_ID=42 python3 -m bw_utils.dds_scope ros2 service call /pgo_batch_optimize std_srvs/srv/Trigger '{}'
```

确认返回 `success: true` 后，回到终端 1 按 `Ctrl+C` 停止建图。

#### 重建一致性三维地图

```bash
cd ~/bw_nav
source install/setup.zsh

ROS_DOMAIN_ID=42 python3 -m bw_utils.dds_scope ros2 run bw_fastlio_nav2 rebuild_pgo_consistent_map \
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
ROS_DOMAIN_ID=42 python3 -m bw_utils.dds_scope ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
```

</details>

### 2. 启动导航

确认建图已结束，在当前终端加载导航环境：

```bash
cd ~/bw_nav
source install/setup.zsh
```

> Skynet 管理的导航默认使用 42。独立手工启动默认 `nav_domain_id:=auto`，需要固定域时显式传入 `nav_domain_id:=42`。导航启动后，在本机新终端加载工作空间并执行 `source ~/.ros/bw_nav/nav_env.sh`，再启动 RViz 或使用 `ros2 node list --no-daemon`。该文件包含实际域号、RMW 和回环设置，只在导航运行期间有效。控制端请使用独立终端。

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
| `footprint_exclude_links` | `L_Shoulder*,L_Elbow*,L_Wrist*,L_Hand*,R_Shoulder*,R_Elbow*,R_Wrist*,R_Hand*` | 从导航/停止区凸包中排除的 URDF link（逗号分隔，支持 fnmatch 通配）；默认排除 Pro 手臂链，避免折叠手臂把前向凸包撑大，置空则包含全部碰撞网格 |

底盘协议 `protocol_version`、机器人版本 `robot_version`、串口 `port_name`、波特率 `baud_rate` 和串口频率 `serial_frequency` 分别默认使用 `v3`、`2.0`、`/dev/bw_chassis`、`4000000` 和 `1000`，按上述配置启动时无需传入。

### 3. 点位记录与导航

导航程序启动后，在本机工作空间根目录执行以下命令。`./points` 自动加载当前导航环境。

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
        ├── bw_bt                   # 行为树任务执行
        └── bw_fastlio_nav2          # 建图、栅格生成、定位与 Nav2 启动
```
