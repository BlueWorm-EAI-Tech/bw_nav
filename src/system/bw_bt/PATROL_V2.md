# 多点巡检宿主接入和恢复

## 先决条件

原有 bw_bt.launch.py 保留双点协议。多点模式先停止旧宿主和导航，再由代理按需启动独立的 patrol_v2.launch.py 和受管导航服务。宿主使用真实时钟，限制每台机器只有一个 bw_bt、一个 Nav2 和一个底盘指令转发器。不要在两台机器人之间共享导航域中的绝对话题。控制域可共用，命名空间必须是各自的 SN。机器人时钟需与服务器同步。控制域和导航域均须隔离非授权 DDS 写入。消息中的 UUID 用于关联，不提供 DDS 鉴权。

1. 在机器人 Ubuntu 环境构建 bw_bt、bw_fastlio_nav2、bw_planning_zones 及依赖。核对 Python 的 rclpy、tf2_ros、Pillow、PyYAML、Shapely 和 Nav2 消息。核实控制域和导航域中实际的话题及 QoS，确保机器人使用 /nav2_odom、/cloud_self_filtered、/local_costmap/costmap、/map、/alignment_status、/planning_zones/mask、/plan 和 /navigate_to_pose。
2. 建图保留人工遥控采集，按 FAST-LIO、回环、PGO、CSF/BBS 流程出图。原生编辑器中用“＋ 区域”选点，“闭合”保存多边形或“生成虚拟墙”把开放折线按墙宽转成禁行多边形。确认边界、禁区、地图和定位点云一致后导出。只读快照不可原地编辑，修改后需发布新地图。
3. 配置同一用户的持久目录。默认根目录为 ~/.local/state/bw-task-agent/maps。代理负责下载，宿主需要读 downloads/releases，写 snapshots、navigation 软链接及状态文件。不要给无关用户写权限。代理容器只读挂载宿主快照目录，绑定和下载目录保留代理所需写权限。
4. 标准原生部署在 ~/bw_nav 更新源码并用 ./install.sh --build-only 构建，确认 install/bw_bt/share/bw_bt/config 下有 bw-patrol-host.service 和 bw-patrol-navigation.service。用户级 systemd 须可用。代理在无宿主订阅时只补建缺少的用户服务链接，并启动独立宿主。已有服务文件不会被覆盖，升级时须合并模板变更，尤其是导航 launch 中的 publish_start_pose:=false。容器或自定义安装需事先在宿主侧注册服务并启动独立宿主。
5. 在 Skynet 地图总览选择设备和版本，确认无人工控制和巡检，点击「地图操作 → 下发地图」。首次下发自动创建导航入口。冷启动要求代理观测到整机持续待机、没有控制输入、导航服务已停且无冲突发布者。已有导航时要求连续静止的里程计。成功后自动绑定定位，无需在终端初始化地图。

## 服务与控制权

config/bw-patrol-navigation.service 是用户级 systemd 模板。其固定名称供切图调用。模板默认不允许底盘运动。按现场路径设置 ~/.config/bw-patrol-navigation.env 中的 BW_NAV_SETUP、BW_MAP_ROOT、ROS_DOMAIN_ID，并保持与 bw_bt_v2.yaml 一致。确认工作区 setup.bash 已链接 ROS 环境。模板沿用所在分支的雷达、里程计和底盘默认值，现场若已有常驻驱动，需按实情关闭对应 start_lidar、start_fastlio、start_serial。勿让两个进程同时访问串口。宿主须独立于被重启的导航服务，运行账号应能访问自己的 systemd 用户总线。

部署前核实 bw_bt_v2.yaml 中的 robot_sn、导航域、控制域及 standby。standby 采用当前地图的米、米、弧度。没有安全待机点时保持 null。不同场地不得直接复用同一待机坐标。自定义配置时在独立宿主服务中使用 ros2 launch bw_bt patrol_v2.launch.py config:=/绝对路径/bw_bt_v2.yaml。禁止重复启动宿主。云端未选地图时使用原有双点协议，选定地图后只在匹配的多点宿主上执行。

BW_ENABLE_MOTION=false 时无运动许可，调度不会收到就绪确认。完成断电急停、独立底盘看门狗、串口控制源、传感器和 TF 检查后，现场人员可在围护试验区内按测试方案启用。先使用低速并保留人工急停。所有距离、限速和里程计阈值均需依据整机标定。包括返回和脱困在内的所有自动指令都要经过同一个中继。人工控制源由整机仲裁器管理，必须实测 VR 和急停优先级。

## 接口和停止条件

| 控制域相对话题 | 内容 |
| --- | --- |
| patrol/v2/command | 启停任务、带 boot_id 的控制续期、人工接管联锁 |
| patrol/v2/result | 协议、命令 UUID、队列、代次、身份、轮次及受理结果 |
| patrol/v2/status | 空闲地图版本、运动阶段、点位、循环次数、停留、速度和路径 |
| navigation/state | 原有位置和姿态遥测 |
| maps/navigation/command、maps/navigation/result | 地图切换及带快照标识的结果 |

导航域 /patrol/guard 回报运行的快照，/patrol/limit 按 20 Hz 限制底盘转发。0.25 秒无速度租约即输出零速。控制代理检查整机健康、VR 与输入模式。管理租约超时 5 秒、到达截止时间、失去定位、地图或传感器异常时中止。没有新鲜静止里程计不能确认停止。速度实测值超过设置值 0.08 m/s 且持续 0.5 秒触发停止。局部简化防护使用 0.85 m 保守禁区净空，狭窄现场需先评估能否通过。目标连续失败最多重试两次，8 秒无运动标为受阻，60 秒持续受阻结束。原地取消与回待机点是不同操作。定位和受阻判断仍需场地验证。

## 切图和恢复

宿主只接受版本标识，从固定目录复核 ZIP 和原生文件，建立不可变快照，记录 switch.json，原子更新 navigation 链接并重启固定用户服务。核对 /planning_zones/snapshot 或运动防护的快照标识、实际地图与禁区掩码摘要和坐标、激光定位收敛、TF、里程计及停稳反馈。启用还要求可用的路径规划和导航动作服务，以及新鲜的 /global_costmap/costmap 完整栅格，禁行区域须为致命障碍或保留的未知格。静止定位无需运动授权，巡检仍须有新鲜的 /patrol/guard。切图期间禁止路线，失败重新选择旧快照，恢复无法确认时保留日志并持续闭锁。重新启动宿主会优先处理未完成事务。恢复前不要手动删除 switch.json。快照清单校验失败需从可信备份恢复原版本。

首次加载失败会停止候选导航，恢复原快照指针。若切换前导航已停止，回滚保留停止状态。「停止导航」只针对当前版本，保留地图和独立宿主。重启后可点「启动 / 重新定位」重新加载所选版本并绑定。常规下发已健康的同一版本时直接确认，无需重启导航。

重启不自动重发上一轮目标。队列标识更换后需要现场核对服务端和宿主是否已停稳、旧任务是否全部隔离，再离线封存 last-route.json 并重新绑定。恢复旧数据库必须先隔离机器人网络、禁用计划、核对未关闭任务及身份。维护前先在云端停止任务，现场确认静止，停用宿主及其导航服务。保留地图快照和日志以便核对。
