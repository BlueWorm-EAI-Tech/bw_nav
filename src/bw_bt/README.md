# bw_bt：巡逻与待机行为树

ROS 2 Humble 功能包。C++ 节点使用 BehaviorTree.CPP v3 管理任务，Nav2 仍负责规划、避障和底盘控制。行为树位于 `behavior_trees/patrol.xml`，启动参数全部放在 `config/bw_bt.yaml`。

## 配置与启动

1. 复制配置文件，填写 `patrol_a`、`patrol_b` 和 `standby`。每个点是 `global_frame` 下的 `[x, y, yaw]`，单位为米、弧度。三个目标未填写时节点拒绝启动，不使用占位坐标控制机器人。
2. 设置 `nav_domain_id`（主导航文档示例为 42）、`server_domain_id`（改成容器实际的 `ROS_DOMAIN_ID`）、`command_topic` 和 `status_topic`。默认 TF 是 `map` → `base_footprint`。用 `ros2 action list -t` 核对两组取消列表，添加实际启用的其他导航 action，移除未启用的 action；列表中的 action 不可用时，节点不会跳过取消后贸然发送新目标。若 Nav2 在命名空间内，也要填真实 action 全名；如果 `/tf`、`/tf_static` 被重映射，可给 `bw_bt_node` 追加标准 ROS remap 参数。
3. 在主导航工作区执行（先启动现有 Nav2 和定位，不需要改它们的 launch）：

   ```bash
   source /opt/ros/humble/setup.bash
   colcon build --packages-up-to bw_bt
   source install/setup.bash
   cp src/bw_bt/config/bw_bt.yaml ~/bw_bt.yaml
   # 编辑 ~/bw_bt.yaml，补齐坐标并核对域号、话题、action。
   ros2 launch bw_bt bw_bt.launch.py config:=$HOME/bw_bt.yaml
   ```

## 行为和状态

- 首条指令前不发目标。`true` 从 A 开始，成功到达后切换目标，持续 A → B → A。重复同值指令不重启任务。失败时发布 `error`，按 `retry_sec` 退避后重试同一目标。
- 切换到 `false` 时，对 YAML 列出的 Nav2 action 发出全量取消请求（包括其他客户端的现有目标），先结束高层导航和航点任务，再清理底层规划、控制、恢复任务。等待取消目标进入终态后才发待机目标；到达后不会重复发送。切回 `true` 时同样先完成当前任务取消，再从 A 开始。取消超时发布 `error`，继续等待或重试，不发送新目标。请勿在 `bw_bt` 管理任务期间让 RViz 或其他客户端持续发送新目标；取消不等于禁用其他客户端。
- `status_hz` 控制发布频率。状态值为 `navigating`、`to_standby`（含切换至待机的取消阶段）、`standby`、`error`。`x`、`y`、`orientation` 来自机器人当前 TF，而非目标点。尚无位姿时使用消息默认数值；TF 丢失或超过 `pose_max_age_sec` 时保留最后有效位姿并发布 `error`，暂停发送新目标。`error` 时不要把位姿当作实时定位。
- 布尔话题是模式指令，不是急停。发布端断开后保持最后收到的模式，不会自动返回待机点。`false` 会在取消旧任务后主动移动至待机点。

## Docker 域收发

同一进程用两个独立的 ROS context：在 Docker 域（`server_domain_id`）订阅 `command_topic`（`std_msgs/msg/Bool`）并向 `status_topic` 发布 `nav_to_server/msg/NavToServer`；在导航域（`nav_domain_id`）读取 TF、调用及取消 Nav2 action。不需要 `domain_bridge`，导航域上的同名控制话题不会触发行为树。

在容器里构建并 source 同一份 `nav_to_server` 接口包。Docker 与宿主机必须能做 DDS 发现并交换数据；同机 Linux 通常使用 `--network host`，Fast DDS 若启用共享内存传输可配 `--ipc=host`，或在宿主和容器侧配置 DDS 使用 UDP。Docker 的 `ROS_DOMAIN_ID` 必须和 `server_domain_id` 相同；不要启用把通信限制在独立网络命名空间回环接口的设置。

默认 Docker 域号为 0，容器未设置 `ROS_DOMAIN_ID` 时自动使用此域。以下使用默认话题，在容器内执行。`command_transient_local: false` 适用于普通 reliable/volatile 发布者，指令应在节点订阅后发出：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0  # 也可不设置，ROS 2 默认使用域 0
ros2 topic pub --once /patrol_enabled std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /patrol_enabled std_msgs/msg/Bool '{data: false}'
ros2 topic echo /nav_to_server nav_to_server/msg/NavToServer
```

## 测试

```bash
colcon test --packages-select bw_bt --event-handlers console_direct+
colcon test-result --verbose
```

集成测试使用虚拟 Nav2 action、TF 和两个 DDS 域，验证容器域收发、导航域同名话题隔离，以及巡逻和待机切换；不控制真实底盘。
