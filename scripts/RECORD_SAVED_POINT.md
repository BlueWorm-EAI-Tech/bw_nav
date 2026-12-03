# 记录导航点位

`start_nav_to_saved_point.sh` 使用的点位来自
`maps/localization_records/global_pose_<时间>.json`。该文件不是手工填写的，
用 `record_saved_point.py` 在机器人到达目标位置时记录当前位姿即可。

## 前提

定位/导航程序必须正在运行，即 `/localization/pose_with_covariance` 有数据、
TF 中存在 `map -> base_footprint`。可以先用正常方式启动导航：

```bash
cd /home/nvidia/nav
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=false rviz:=true
```

建议 `enable_motion:=false`，此时底盘不会响应 Nav2 指令，只用于建图/定位；
用遥控器或手动方式把机器人推到目标位置。

## 记录

另开一个终端：

```bash
cd /home/nvidia/nav
./start_record_point.sh
```

脚本先计算三维地图 PCD 的 sha256，然后每秒打印一次当前位姿：

```
当前位置 map: x=+2.004 y=-4.449 yaw=+3.21°（定位年龄 0.05 s）  回车记录
```

把机器人移动到目标位置后按**回车**记录，终端显示：

```
已记录：/home/nvidia/nav/maps/localization_records/global_pose_20261106_131500.json
  导航目标 map -> base_footprint：x=2.004300 m, y=-4.449400 m, yaw=-6.700°，
  定位年龄 0.049 s
```

同一个终端可以继续按回车记录下一个点，输入 `q` 或 Ctrl+C 退出。

## 记录文件内容

- `localization_pose`：`/localization/pose_with_covariance` 中的 `map -> body` 位姿；
- `navigation_base_pose`：同一时刻 TF 中的 `map -> base_footprint` 位姿，
  这是 `navigate_saved_point.py` 实际使用的目标；
- `map_identity`：PCD 路径与 sha256，导航前会重新校验，地图换过后旧点位会被拒绝；
- `occupancy_map_yaml`：二维占据地图 YAML 路径。

同时会把同一份内容写入 `maps/current_global_pose.json`。
不需要时加 `--no-update-current`。

## 使用新点位导航

```bash
./start_nav_to_saved_point.sh --pose-file \
  /home/nvidia/nav/maps/localization_records/global_pose_20261106_131500.json
```

## 其他参数

```bash
./start_record_point.sh --help
```

- `--pcd` / `--map-yaml`：记录中引用的地图文件，只有换过地图时才需要改；
- `--now`：不等待回车，拿到第一个新鲜位姿立即记录一次后退出（适合脚本调用）；
- `--output-dir`：记录目录，默认 `maps/localization_records`；
- `--pose-timeout`：等待定位话题的秒数，默认 600。
