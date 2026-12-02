# 五次 MINCO + 差速 NMPC

面向 ROS 2 Humble，包含实车 Nav2 控制插件和独立仿真节点。借鉴 [navi_minco_bit](https://github.com/Walker152/navi_minco_bit) 的最小 jerk、分段时间和空间联合优化，以及 [differential-drive-robot](https://github.com/giulioturrisi/differential-drive-robot) 的 unicycle 模型和逐步时域参考。数值核心使用 NumPy / SciPy，不依赖 acados 或 ROGMap；本地闭环测试使用独立的 Gazebo 仿真包。

```text
guide_path (Path) → minco_planner → reference_trajectory (TimedTrajectory)
                                                        ↓
odom (Odometry) → diffdrive_controller → minco_cmd_vel (Twist: vx, wz)
```

- 优化器：二维五次分段 MINCO，固定首尾 P/V/A，优化中间点和段时长；考虑 jerk、总时间、路径吸引、圆障碍、速度、加速度及差速转向角速度，数值采样验收。
- 控制器：根据明确的轨迹生效时间和逐点相对时间重建参考，逐预测步向 NMPC 提供 `[x, y, yaw, v, w]`。`yaw` 由前进方向的切线得到，`w` 由速度和加速度计算；控制量是车体系前进速度及 yaw rate，有幅值和变化率限制。控制器根据 **ROS 时间**推进，不按最近路径点丢弃时间设计。
- ROS 节点输入要求 `guide_path`、`reference_trajectory`、`odom` 都使用同一个固定坐标系（默认 `odom`，节点不做 TF 自动转换）。轨迹话题使用可靠、Transient Local、深度 1；速度话题默认是 `minco_cmd_vel`，不会接管现有底盘话题。部署应保留一个明确的速度命令源和下游超时停车机制。
- `minco_planner` 可从 `waypoints: [x0, y0, x1, y1, ...]` 参数启动，或接收 `guide_path`；`obstacles: [cx0, cy0, radius0, ...]` 为可选圆障碍，`clearance` 是额外余量（需要自行覆盖底盘外形）。这个独立规划节点不包含地图搜索或在线代价地图；圆障碍和约束验收不是连续碰撞证明。实车接入使用下节的 Nav2 插件。
- `reference_trajectory` 中 `stop=true` 用于主动取消并减速；`stop_at_end=true` 要求终点速度与加速度为零。里程计超时、轨迹损坏或求解失败时停止跟踪并按限加速度降速。应在可控环境下验证上下游的速度指令时间、坐标系、停车响应和实际轮速上限。

## 实车 Nav2 接入

用原 MID360 启动命令加 `controller_mode:=minco`；改为 `controller_mode:=rpp` 或省略参数恢复原控制器。切换需要退出并重启导航。MINCO 模式中 `bw_minco_navigation/MincoController` 接收现有 Nav2 路径，将其整体变换到局部代价地图坐标系 `camera_init`；`minco_nav2_worker` 使用 `/nav2_odom` 生成并跟踪五次时空曲线。它只向 Nav2 插件回传带路径标识的候选指令，不另发底盘速度。现有到点容差、路径规划、速度平滑、命令转换和串口配置不变。

局部代价地图检查当前 footprint 和未来 0.6 s 的候选命令弧线。轨迹超时、不新鲜的命令、跟踪偏差过大或 footprint 检查不通过都会拒绝继续跟踪，交由 Nav2 原有机制处理。工作节点不是在线避障规划器：其优化仅依赖 Nav2 原路径，并限制偏离原路径；实车首轮使用短距离开阔路线，拒绝时先取消目标，不自动绕过故障。实车首轮步骤见[工作区说明](<../../README.md>)。

## 本地仿真

轨迹接口由现有 `bw_interface` 提供：`bw_interface/msg/TimedTrajectory` 和 `bw_interface/msg/TimedTrajectoryPoint`。旧独立接口包已移除，现有发布者和订阅者应重新构建并加载新 overlay。

`bw_minco_sim` 是本地 Gazebo Classic 11 仿真包，整个目录已加入 `.gitignore`，不随代码提交。复用 `bw_std_description` 中的 V6 底盘。V6 是三轮全向底盘；本例仍用差速 NMPC，只命令车体的 `vx` 和 `wz`（`vy=0`）。仿真中的里程计来自 Gazebo，规划器和控制器使用 Gazebo `/clock`。使用单独 overlay 构建，避免覆盖现有导航环境：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base log/minco_gazebo build --build-base build/minco_gazebo \
  --install-base install/minco_gazebo --packages-up-to bw_minco_sim --symlink-install
source install/minco_gazebo/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=61 ROS_LOG_DIR="$PWD/log/minco_gazebo/ros"
export GAZEBO_MASTER_URI=http://127.0.0.1:11461
ros2 launch bw_minco_sim minco_sim.launch.py
```

启动时加 `gui:=true` 可打开 Gazebo 窗口。另一个终端加载同一 overlay、使用同一 ROS Domain，先启动被动验收节点，再运行仿真 launch：

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=61 ros2 run bw_minco_sim launch_check
```

验收节点观测 `/minco_sim` 下的轨迹、速度指令、Gazebo 里程计以及控制器状态，不模拟底盘，也不发控制命令。
