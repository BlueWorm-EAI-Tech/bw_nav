# ROS 2 / Jetson Orin 资源监控

`ros_monitor.py` 用于回答“哪个本机进程/线程忙，以及 Jetson 同时处于什么硬件状态”。
它不测量话题 Hz、消息延迟、回调执行时间或 TF 等待时间，也不修改导航、功耗或时钟配置。

## 安装与启动

必需 Python 3 和 `psutil`；Rich 仅用于交互式终端原地刷新：

```bash
python3 -m pip install psutil rich
```

不再依赖 pynvml。使用与导航相同的 ROS 环境、工作空间、ROS_DOMAIN_ID 和 RMW 设置。
在 `nav_1/nav` 目录中，例如 ROS Humble：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/ros_monitor.py
```

先启动导航，再另开终端采集 120 秒：

```bash
python3 tools/ros_monitor.py --duration 120 \
  --output-dir "monitor_logs/$(date +%Y%m%d_%H%M%S)"
```

输出目录必须是新目录，避免覆盖已有记录。默认每秒采样，ROS 图每 10 秒刷新；
`ros2 node list` 默认 3 秒超时，后台执行，不阻塞显示。首次 CPU 样本为空，下一次开始有值。
Ctrl-C 或到达时限都会关闭日志，并停止本脚本启动的 tegrastats；不会调用全局 `tegrastats --stop`。
ROS 发现命令正在运行时，退出可能额外等待最多约 `--ros-timeout` 秒。

Orin 上默认在 PATH 中查找 `tegrastats`。如果不在 PATH 中，请指定实际安装路径，例如：

```bash
python3 tools/ros_monitor.py \
  --tegrastats /usr/bin/tegrastats \
  --duration 120 --output-dir monitor_logs/orin_first_run
```

没有该工具或权限不足时，界面会显示原因，进程采样继续工作。脚本不会自动运行 sudo。
如需提权，应先确认具体错误和本机权限策略；不要直接用 sudo 启动整个监控，避免丢失 ROS 环境。

## 看哪些列

| 指标 | 含义 |
| --- | --- |
| CPU / USR / SYS | 相邻两次采样的 CPU 时间差；100% 为一个逻辑核，多线程进程可超过 100% |
| RSS MiB | 进程驻留内存，包含共享页，不应直接对所有进程求和当作整机占用 |
| Thr | 进程线程数 |
| HotTID:CPU% | 本轮最忙线程的 TID 和 CPU 使用率；线程首次出现时需等待下一次采样 |
| CPU %（顶部） | 每逻辑核使用率；首轮显示空列表表示尚未形成窗口 |
| Jetson cpu | tegrastats 原始每核负载与频率，如 `12%@729`，`off` 表示离线 |
| gpu_pct / gpu_mhz | 整机 GPU 使用率及一个或多个 GPC 时钟，不是各 ROS 节点的 GPU 使用率 |
| emc_pct / emc_mhz | tegrastats 报告的内存控制器利用率及频率 |
| temperatures_c / power_mw | 日志中能够解析到的温度和功率字段 |

字段缺失显示为空/不出现，不用 0 代替。硬件数据超过 `max(3 秒, 3 × 采样间隔)` 未更新时标记
STALE 并清空当前硬件指标；工具结束时也不继续把最后一个值当作当前值。
原始输出保留，方便检查不同 JetPack 版本的字段差异。系统时间戳含本机时区偏移，
CPU 计算和采样时限使用单调时钟，不受校时影响。

## PID 对应与限制

每个 PID 只采一次、显示一行，关联的节点列在同一行；不递归合并子进程，避免重复统计。
优先匹配进程参数里的 `__node` / `__name` 和 `__ns`，然后尝试精确可执行文件/脚本名。
仅凭系统进程列表无法完整建立 ROS 节点与 PID 的关系；远端节点、容器边界、组件、
节点重名或默认节点名不同等情况可能显示 unresolved/ambiguous，这是明确的未知状态。
可执行文件名回退仍属于启发式，首次采集应核对关键 PID。

内置导航别名：`/laser_mapping=fastlio_mapping` 和
`/live_ground_obstacle_segmentation=laser_map_ground_grid`。
可追加/覆盖，名称空间要写完整；组件同属一个容器时可映射到相同的容器可执行文件名：

```bash
python3 tools/ros_monitor.py \
  --alias /robot/laser_mapping=fastlio_mapping
```

如果有多个相同可执行文件，脚本不会取第一个猜测。先通过 launch 输出或进程列表确认 PID，
再直接指定要跟踪的进程；`--pid` 在 ROS 未配置或发现失败时也有效：

```bash
python3 tools/ros_monitor.py --pid 1234 --pid 5678
```

PID 消失会显示状态；PID 被复用时重置 CPU 基线。手工指定的 PID 如果被系统复用，
之后会显示新进程的资源，因此应同时关注进程名和 CSV 的 `created` 字段。

## 输出文件

- `processes.csv`：每轮每 PID 的 CPU、RSS、线程指标，节点关联和采样状态。
- `system.csv`：每核 CPU、内存、硬件结构化 JSON、数据年龄、ROS 发现状态、未解析节点和采样耗时。
- `tegrastats.log`：子进程输出的每一行，附本机接收时间戳，包含工具报错。
- `metadata.json`：启动时间、主机名、命令行参数和与 ROS 发现相关的环境变量。

日志每轮写入并刷新到文件对象，便于运行中查看；不保证突然断电时的数据落盘。
`sample_ms` 是主采样循环耗时，不包含后台 ROS 发现、硬件采集、显示和写盘的全部成本。

## 控制采集开销

```bash
python3 tools/ros_monitor.py --interval 2 --discovery-interval 15 --no-threads
python3 tools/ros_monitor.py --plain --tegrastats off
python3 tools/ros_monitor.py --help
```

默认不订阅任何点云或图像。建议先做一次监控开启/关闭对照，确认采集本身没有明显影响。
以相同场景采集“静止完成初始化”和“执行导航”两组数据，另行记录关键话题频率，
再把低频出现的时段与 CPU、最忙线程、频率、温度及内存变化对应。

## 本地测试

```bash
python3 -m unittest discover -s tools/tests -v
```

测试包含 CPU 差分、命名空间/歧义、PID 重用、Orin 格式解析、过期遥测、缺失工具、
完整 CSV 采集、子进程退出清理，以及 ROS 命令超时不阻塞显示。
硬件管道测试使用模拟输出；仍需在真实 Orin/JetPack 环境中确认实际工具输出及采集开销。
