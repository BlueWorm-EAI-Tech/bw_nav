# 一键导航到已记录点位

保存新点位的步骤见 [RECORD_SAVED_POINT.md](RECORD_SAVED_POINT.md)：
机器人到位后另开终端运行 `./start_record_point.sh`，按回车即可生成
`maps/localization_records/global_pose_<时间>.json`。

在原导航终端按 Ctrl+C 停止已有导航，然后执行：

```bash
cd /home/nvidia/nav
./start_nav_to_saved_point.sh
```

脚本自动加载 ROS 2 和工作空间环境，使用用户给定的 V3 底盘参数启动导航，
并设置 `rviz:=false`。默认目标固定为 2026-11-05 21:40:08 的记录：
`maps/localization_records/global_pose_20261105_214008.json`。

Nav2 的目标参考点是 `base_footprint`，因此使用记录中的底盘位姿：
`map` 坐标系下 X=0.2754675274 m、Y=0.0746263623 m、Yaw=-0.8789318282°。
目标投影到平面，Z=0，四元数只保留 Yaw。

启动后等待有效定位、当前 TF、导航动作服务和各生命周期节点就绪；
防碰撞节点处于 inactive 时重试正常激活，确认 active 后才发送目标。
收到 NavigateToPose 的成功结果后，发布停车指令并关闭本次启动的程序。
导航失败、超时或 Ctrl+C 同样取消当前目标、停车并清理进程。
已有导航实例运行时直接报错，避免重复占用雷达和底盘串口。

仅预览目标和启动命令（不启动导航）：

```bash
./start_nav_to_saved_point.sh --dry-run
```

等待定位/导航就绪默认最多 600 秒；目标执行默认最多 900 秒，可调整：

```bash
./start_nav_to_saved_point.sh --startup-timeout 600 --navigation-timeout 1200
```

使用其他同格式记录：

```bash
./start_nav_to_saved_point.sh --pose-file /absolute/path/to/pose.json
```

每次运行的导航日志、实际目标及结果保存在
`log/saved-point-navigation/<时间>/` 的 `navigation.log`、`goal.json`、`result.json`。
退出码：成功为 0，失败为 1，收到停止信号为 130。
