# 绘制禁行区、记录点位与验证导航路线

完成[扫描并建图](README.md#1-扫描并建图)后，先在地图上圈出禁行区，再记录机器人应到达的位置和朝向。本指南用 `p1 → p2 → standby` 演示一次巡检和返回待命点。

**你指定停靠点和经过顺序，Nav2 根据地图、禁行区和现场障碍规划每一段路径。** 当前编辑器不支持手绘固定行驶轨迹。

| 要做的事 | 使用的工具 | 保存结果 |
| --- | --- | --- |
| 让全局规划绕开某个区域 | 禁行区编辑器的「＋ 区域」 | 地图旁的 `mid360_pgo_csf.planning_zones.yaml` |
| 保存机器人位置和车头朝向 | 在目标位置运行 [`./points`](points) | `maps/points.json` |
| 在图片上标出位置供人查看 | 编辑器的「PNG 点位」和「导出 PNG」 | 标记仅用于导出，不写入导航点位文件 |
| 临时指定一个目标 | RViz 的 Nav2 Goal | 发送导航目标，不保存命名点位 |

以下命令在机器人 Ubuntu 的 Bash 终端执行。默认工作空间为 `~/bw_nav`，用户 `lanchong` 对应 `/home/lanchong/bw_nav`。重新建图可能改变坐标原点，请先备份旧配置，按新地图核对所有禁行区和点位。

## 1. 在导航地图上绘制禁行区

建图结束后，在有图形桌面的终端运行。离线绘制无需启动导航或底盘。

```bash
cd ~/bw_nav
source install/setup.bash
ros2 run bw_planning_zones planning_zone_editor \
  --map "$HOME/bw_nav/maps/nav2/pgm_v2/mid360_pgo_csf.yaml"
```

选择导航使用的 CSF 地图，保持同名 `.pgm` 和 `.yaml` 在同一目录。`mid360_pgo_bbs.yaml` 用于重定位，`map_preview.png` 仅用于对比预览。若启动导航时指定了 `map_yaml`，编辑器也要打开同一份 YAML。

1. 滚轮缩放，按住右键或中键拖动地图，找到需要绕开的区域。
2. 点击「＋ 区域」，用左键沿边界依次放置至少三个顶点。按 Backspace 撤销上一个顶点，按 Esc 取消本次绘制。
3. 点击首个顶点或按 Enter 闭合。边界不能自交。选中区域后可拖动顶点、重命名或删除。
4. 确认区域已启用，点击「离线保存」。重新打开地图，核对区域位置与启用状态。

默认配置保存在 `~/bw_nav/maps/nav2/pgm_v2/mid360_pgo_csf.planning_zones.yaml`。导航启动时自动读取该文件，原始 PGM 保持不变。

> **给车身留出余量。** 禁行区只约束全局规划，不会自动为车身留出净空，也不直接限制局部控制、脱困或人工遥控。沿危险区域外侧留足安全距离，确保机器人起点、目标点和通道都在安全范围内。临空边缘等危险位置仍需现场防护。

### 导航运行时修改禁行区

先暂停任务并停车。在新终端执行 `cd ~/bw_nav`、`source install/setup.bash` 和 `source ~/.ros/bw_nav/nav_env.sh`，再运行上面的编辑器命令。连接到当前地图的区域服务后点击「提交修改」。在 RViz 核对红色填充，等全局代价地图更新后再检查重新规划的路径。

若提示配置冲突，先保留需要的草稿信息。「读取当前」会在确认后放弃草稿并加载线上配置。自定义配置路径和图片导出步骤见[禁行区编辑器说明](src/plugins/bw_planning_zones/README.md)。

## 2. 启动定位并核对地图

首次核对使用 `enable_motion:=false`，关闭导航运动输出。在终端 1 按实机选择底盘接口。以下示例适用于 **STD 单底盘、试跑时由导航进程直连串口**。

```bash
cd ~/bw_nav
source install/setup.bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  urdf_model:=std mantis_protocol_version:=v3_chassis \
  chassis_backend:=serial enable_motion:=false rviz:=true foxglove:=false
```

整机 V3 使用 `mantis_protocol_version:=v3`，Pro 2.0 使用 `urdf_model:=pro`。本分支默认使用 `chassis_backend:=sdk`，仅在 `chassis_backend:=auto` 时才根据 `start_serial` 选择接口。上面的串口模式在关闭运动输出时不会打开串口。启用运动前，确认没有其他程序占用串口。已通过 SDK 接入遥操作的设备应沿用 SDK 配置。

保持终端 1 运行。等重定位完成，在 RViz 核对机器人位置、车头朝向、墙体轮廓和红色禁行区。若位置或朝向与现场不符，先排查定位，再记录点位。

## 3. 记录巡检点和待命点

用现场已有的遥控方式将机器人移至第一个巡检点。选择地图上的空闲区域，避开禁行区边缘，调整到期望的到达朝向并停稳。在终端 2 执行以下命令。

```bash
cd ~/bw_nav
./points
```

1. 核对终端打印的 `map → base_footprint` 位姿。坐标单位为米，`yaw` 显示车头朝向角度。
2. 在「是否保留该点位？」输入 `y`，再输入名称 `p1`。若名称已存在，核对后再决定是否覆盖。
3. 分别移到第二个巡检点和待命点，每次停稳后重新执行 `./points`，依次保存为 `p2`、`standby`。
4. 执行 `cat ~/bw_nav/maps/points.json`，核对三个名称、坐标和朝向。

**记录时不带点位名。** `./points p1` 会请求机器人前往已有的 `p1`。若提示没有新鲜位姿，检查终端 1 的定位状态和导航域。`./points` 默认自动加载 `~/.ros/bw_nav/nav_env.sh`。

## 4. 分段验证导航路线

**以下操作会让机器人移动。** 确认急停可用、通道安全、无人执行其他导航或巡检任务。停止终端 1 的导航进程，沿用已核对的启动参数，将 `enable_motion:=false` 改成 `enable_motion:=true`，重新启动并再次确认定位。

在终端 2 的 `~/bw_nav` 目录中按表逐条执行。每次发送目标前，`./points` 会先取消 Nav2 上正在执行的导航目标。

| 顺序 | 命令 | 到达后检查 |
| --- | --- | --- |
| 1 | `./points p1` | RViz 中的全局路径绕开禁行区，机器人到达第一个巡检点 |
| 2 | `./points p2` | 机器人安全通过沿途通道，在第二个巡检点按预期朝向停稳 |
| 3 | `./points standby` | 机器人返回待命位置，车头朝向正确 |

每段等终端显示「导航成功」并确认实车停稳后再继续。若路径异常或导航失败，停止试跑，检查定位、可通行宽度和目标位置。执行 `tail -n 10 ~/bw_nav/log/points.log` 查看最近的出发及结果记录。

若路线需要经过指定通道，可在通道内安全、宽敞的位置额外记录一个中间点，分段前往。每段仍由 Nav2 规划，实际轨迹可能随现场障碍变化。

### 可选的双点循环巡检

本分支启动导航时会自动尝试启动 `bw_bt`，默认从 `maps/points.json` 读取 `p1`、`p2` 和 `standby`。首次记录或修改点位后，重启导航以加载新坐标。检查启动日志中的 `patrol_a`、`patrol_b` 和 `standby` 是否对应预期位置，确认服务域与导航域不同。不要同时运行另一套独立巡检服务。

启动服务不会自动出发。收到 `start` 后从 `p1` 开始，在 `p1` 与 `p2` 间循环。收到 `stop` 后取消当前任务并前往 `standby`。**巡检停止指令会触发返航，紧急停车请使用现场急停。** 指令话题、域配置及控制权要求见 [bw_bt 巡检说明](src/system/bw_bt/README.md)。

## 5. 备份本次地图和配置

将[同一次建图生成的五个地图文件](README.md#导航地图文件)与下面两个文件一起备份，保留相对目录结构。

- `maps/nav2/pgm_v2/mid360_pgo_csf.planning_zones.yaml` 保存禁行区。
- `maps/points.json` 保存命名点位及朝向。

换图后若提示禁行区配置与地图不匹配，先备份旧配置并移出默认路径，再打开新地图重新绘制。点位文件中的旧坐标也要逐一复核，必要时重新记录。
