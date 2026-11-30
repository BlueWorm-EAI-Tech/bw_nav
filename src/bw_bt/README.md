# bw_bt：宿主巡检执行与跨域遥测

宿主机运行现有 Nav2 和定位，`bw_bt` 是唯一的巡检执行器。容器 `bw_task_agent` 通过版本化 JSON topic 下发启停、接收回执与位姿，读取宿主只读地图快照上传云端。已移除布尔开关、返回待机点与 `nav_to_server` 依赖。

完整构建、快照发布、Docker挂载、配置及验收说明见同级应用仓库 [HOST_NAVIGATION.md](../../../bw_teleoperate_ws/src/bw_task_agent/HOST_NAVIGATION.md)。

## 配置

- 复制 `config/bw_bt.yaml`，填写实际 `robot_sn`、导航域与容器域号、状态文件和地图快照目录。
- `patrol_a/b` 是 `map` 坐标系 `[x米,y米,yaw弧度]`，并填写 `route_snapshot_id`。地图或路线不完整时仍可上报诊断，启动巡检明确失败。
- 取消列表只填实际启用的Nav2 action，缺少服务不会跳过；停止等待取消终态及新鲜里程计确认静止。
- `map_topic` 默认 `/map`，`odom_topic` 默认 `/nav2_odom`，定位诊断默认 `/alignment_status`。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to bw_bt
source install/setup.bash
ros2 run bw_bt publish_map_snapshot.py --source /etc/bw/map_sources.json --root /srv/bw/maps
# 从同一release加载Nav2/定位，确认完成后以同一来源加--activate发布active指针。
ros2 launch bw_bt bw_bt.launch.py config:=/etc/bw/bw_bt.yaml
```

跨域 topic 均为 `std_msgs/String`，固定SN命名空间：`/<SN>/patrol/navigation/{command,result,lease}`、`/<SN>/navigation/state`。启停请求具有命令、队列、身份、轮次及代次；宿主落盘后执行，重复启动不重置目标，截止与租约独立兜底。停止不移动到待机点。

默认导航速度relay要求导航域 `/<SN>/patrol/motion_permit` 的20Hz Bool许可；宿主退出或许可超过0.3秒时输出零速。宿主重启仅停止，不自动恢复巡检。保持 `patrol_gate_enable:=true`；独立手动Nav2实验才关闭它。

```bash
colcon test --packages-select bw_bt bw_fastlio_nav2 --event-handlers console_direct+
colcon test-result --verbose
```

协议gtest覆盖持久去重、进程重启、旧代次和控制租约；ROS2联测使用两个DDS域、真实宿主节点及虚拟Nav2 action，验证重复启动、确认静止、租约与定位过期。Windows开发机不具备ROS2编译环境，应在Ubuntu/ROS2 Humble完成此验证后部署。
