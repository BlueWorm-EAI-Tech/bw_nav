# bw_bt：宿主导航巡逻

`bw_bt` 在宿主运行，通过 Docker 域接收巡逻启停、持续发布位姿与状态，通过导航域调用 Nav2。只使用下列两个跨域业务话题，类型均为 `std_msgs/msg/String`，JSON 位于 `data`：

| 话题 | 方向 | JSON |
|---|---|---|
| `/<SN>/patrol/navigation/command` | Docker → 宿主 | `{"action":"start"}` 或 `{"action":"stop"}`；拒绝额外字段。 |
| `/<SN>/navigation/state` | 宿主 → Docker | `{"x":1.25,"y":-0.8,"orientation":[0,0,0,1],"status":"navigating"}`。 |

位姿来自 `map → robot_base_frame` 的实时 TF，坐标单位为米，`orientation` 顺序为 `[qx,qy,qz,qw]`。TF 或定位诊断无效时，三项位姿字段全部为 `null`。状态取 `navigating`（巡检中）、`to_standby`（取消旧任务／前往待机）、`standby`（位姿确认在待机点）或 `error`（异常或尚未导航且不在待机点）。不单独发布命令回执，不收租约，不发送地图字段。

- 节点启动不会派发目标。`start` 从 A 点开始循环巡检；重复 `start` 不重启当前巡检。`stop` 先取消已有任务并确认终态，再去待机点；重复 `stop` 不重复派发待机目标。前往待机时收到 `start`，先取消待机目标，再重新从 A 开始。
- 无有效 TF 或定位诊断、目标不在本地 `/map` 自由区域等条件下不派发目标；运行中失效时取消当前导航，不自动恢复。巡检及待机不读取云端地图绑定或地图快照文件。文件快照发布器仍可独立运行。

## 配置与启动

使用导航的 `start_bw_bt:=true` 可自动生成双点巡检配置，按实际行为插件选择取消服务。已运行独立巡检服务时保持关闭。独立启动时，默认 YAML 对应 MINCO + ESDF。RPP 或关闭 ESDF 时，按 YAML 注释调整执行动作。

默认配置要求收到 `/nav/control_clear` 的有效放行信号。控制权变化或放行信号超过 0.5 秒未更新，巡检和返航任务都将中止，恢复后需要新指令。旧版独立配置缺少 `require_control_guard` 时沿用旧模式，升级时建议显式设置为 `true`。

复制 `config/bw_bt.yaml`，填写 `patrol_a`、`patrol_b` 与 `standby`（`map` 坐标系下的 `[x米,y米,yaw弧度]`），并核对 Nav2 action 列表和域号。`standby_xy_tolerance`、`standby_yaw_tolerance` 应与 Nav2 goal checker 一致。Docker 域默认 `0`，导航域默认 `42`。两端应使用同一 SN；`robot_sn` 默认留空，由 launch 调用 `bw_utils.sn_utils.get_robot_sn()`，在测试环境可通过 YAML 显式覆盖。直接调用 `bw_bt_node` 时须提供有 `robot_sn` 的 YAML，或在文件路径后传入 SN。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to bw_bt
source install/setup.bash
ros2 launch bw_bt bw_bt.launch.py config:=/etc/bw/bw_bt.yaml
```

```bash
colcon test --packages-select bw_bt --event-handlers console_direct+
colcon test-result --verbose
```

联测使用两个 DDS 域、虚拟 Nav2 action 以及本地 TF、诊断和栅格地图。无地图快照文件或云端服务参与。

## 多点巡检和云端切图

双点入口保持原有行为。多点宿主、守护导航服务、地图初始化和故障恢复见 [多点巡检接入](PATROL_V2.md)。同一台机器人同时只运行一种巡检宿主。
