# rqt_bw_map_tuner

三维一致性点云地图（PCD）转 Nav2 PGM/YAML 的动态调参面板：所有转换参数均可在
GUI 内实时修改，节点在后台重跑地面分割与栅格投影，预览图、点云与统计立即刷新；
预览支持 RViz 风格的 3D 轨道视图（可自由旋转/平移/缩放），满意后一键保存，输出与
`pcd_to_nav2_map` 命令行工具**字节级一致**。

![面板预览](doc/map_tuner_panel.png)

## 组成

| 部分 | 位置 | 作用 |
| --- | --- | --- |
| `map_tuner` 节点 | `bw_fastlio_nav2/src/map_tuner_node.cpp` | 缓存点云、执行转换、发布预览/点云/统计、响应服务 |
| `rqt_bw_map_tuner` 面板 | 本包 | 参数编辑器、2D 栅格 / 3D 轨道视图与点云预览、保存/载入/复制 CLI |

节点接口：

- 话题 `~/map`（`nav_msgs/OccupancyGrid`，100=占据、0=自由、-1=未知，transient local）
- 话题 `~/cloud`（`sensor_msgs/PointCloud2`，x/y/z/intensity，transient local；
  intensity 即分类：0=地面、1=障碍、2=滤波后未入图）
- 话题 `~/stats`（`std_msgs/String`，JSON，含点数、栅格尺寸、障碍连通块数、耗时、
  请求序号等）
- 服务 `~/reload`、`~/render`、`~/save`（均 `std_srvs/Trigger`）
- 参数 39 个，默认值与 `pcd_to_nav2_map` 完全一致；工具栏另有「导航预设」
  「BBS 预设」「墙体预设」三套一键配方（见下文）

## 构建

```bash
cd <workspace>
colcon build --packages-select bw_fastlio_nav2 rqt_bw_map_tuner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`map_tuner` 的 CSF 分割是计算热点：不加 `-DCMAKE_BUILD_TYPE=Release` 时默认构建
没有优化，单次渲染会从约 80 ms 退化到约 450 ms（2 万点一致性地图）。

若工作区里 `bw_fastlio_nav2` 的部分运行依赖尚未构建（`package.xml` 中的
`bw_interface`、`fastlio_lc_pgo`、`livox_ros_driver2` 等 exec_depend），colcon
会因找不到它们的 `share/<pkg>/package.sh` 而拒绝构建。这些依赖不参与
`map_tuner` 的编译与运行，可以显式跳过：

```bash
colcon build --packages-select bw_fastlio_nav2 rqt_bw_map_tuner --symlink-install \
  --packages-ignore bw_interface fastlio_lc_pgo livox_ros_driver2 ndt_omp_ros2 \
  bw_utils fast_lio lidar_localization_ros2 bw_serial \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

整机依赖补齐并正常构建全工作区后，直接用上面的 `--packages-select` 命令即可。

## 运行

一条 launch 同时拉起节点和 rqt 面板：

```bash
ros2 launch rqt_bw_map_tuner map_tuner.launch.py \
  input_path:=$HOME/maps/map_consistent.pcd \
  output_prefix:=$HOME/maps/nav2/office
```

也可以分开启动。只给 `input_path` 时节点也会在 PCD 同目录按同样的顺序自动
查找轨迹文件，raycast 自由空间无需再显式传 `poses_file`：

```bash
# 终端 1
ros2 run bw_fastlio_nav2 map_tuner --ros-args -p input_path:=/path/map.pcd

# 终端 2（独立窗口，无需加载整个 rqt）
ros2 run rqt_bw_map_tuner map_tuner

# 或作为 rqt 插件
rqt --force-discover -s rqt_bw_map_tuner/MapTuner
```

首次安装或新构建后若插件列表里看不到，加 `--force-discover` 让 rqt 重新扫描；
仍看不到时检查 `ros2 pkg prefix rqt_bw_map_tuner` 下是否存在 `plugin.xml` 与
`share/ament_index/resource_index/rqt_gui/*`。

## 使用流程

1. 在「输入与输出」里选择 PCD，或直接点「载入…」；节点读入后立即渲染。选择
   PCD 后面板会自动在它同目录按 `optimized_poses_batch.txt` →
   `optimized_poses.txt` → `odom_poses.txt` → `poses.txt` → `trajectory.txt`
   的顺序查找轨迹文件，把第一个命中的填进「轨迹位姿文件」并随 PCD 一起下发；
   手动填过的路径不会被覆盖，换 PCD 时自动值会重新匹配，新目录没有候选文件
   则清空，避免误用上一张图的轨迹。
2. 拖动「地面分割（CSF）」「障碍提取」「栅格投影」中的滑块，面板 160 ms 合并
   一次参数更新并触发重渲染，右上角状态点显示 idle/loading/rendering/ok/error。
   「障碍聚团半径」先对占据层做圆盘闭运算，把同一物体的多个回波（椅腿、桌角）
   并成实心团；它只能填比 2×半径更窄的缝，不会在两物体之间画出长线。
   「连通域最小格数」随后在 3×3 邻居阈值之后、占据膨胀之前删除小于 N 格的
   8 连通占据块：点级过滤会把稀疏墙打碎时，用它按整条墙去斑，而不是逐点丢弃。
   生产导航图用聚团 0.10 m、连通域 20 格；BBS 图两者都保留原始值。
3. 预览上方的「视图」下拉可在「3D 点云」（默认）与「2D 栅格」间切换。2D 视图支持
   滚轮缩放、左键平移、双击适应窗口；放大到单格 ≥12 px 时显示栅格线，底部状态栏
   实时显示光标的世界坐标与占据状态。
4. 预览上方的「显示点云」把本次渲染使用的滤波点云叠加到栅格/地面上：「按分类」时
   绿=地面、红=障碍、蓝=未入图，「按高度」时按 z 值渐变；可调 1–6 px 点大小。
5. 满意后点「保存」（需先设置输出前缀），生成 `<prefix>.pgm` 与 `<prefix>.yaml`。
6. 「复制 CLI」把当前参数拼成可直接粘贴的 `ros2 run bw_fastlio_nav2
   pcd_to_nav2_map ...` 命令，便于批量/无头复现；「导航预设」「BBS 预设」
   「墙体预设」一键套用对应配方（见下节）。

修改 `input_path` 会强制载入新点云，即使关闭了「自动渲染」；其余渲染参数在关闭
「自动渲染」时只更新数值、不触发渲染，点「渲染」立即按最新参数出图。

## 点云叠加

节点把每次渲染实际使用的滤波点云（体素降采样后的点）发布到 `~/cloud`，面板用同
一网格/比例尺把它栅格化后画在 PGM 之上，因此点与栅格严格对齐：

- `intensity=0`：CSF 地面点；`intensity=1`：通过高度窗与离群点过滤的障碍点；
  `intensity=2`：参与了地面/障碍判断、但最终没有写进栅格的点。
- 点云只影响预览，不参与 PGM/YAML 写出；关闭「显示点云」后行为与旧版一致。
- 点数超过 300000 时按等步长抽稀后再发布，避免大图拖慢 DDS 与重绘；预览右上角
  「点云 N」显示实际绘制的点数，悬停可看三类点的数量。
- 点层缓存以（点云版本、缩放、视图中心、画布尺寸、点大小、着色方式）为键，平移/
  缩放时才重建，参数不变时不重复计算。

## 3D 视图

3D 视图用轨道相机在软件里做透视投影，不依赖 OpenGL，Xvfb / 远程桌面下同样可用：

- 左键拖拽旋转，中键或右键拖拽平移，滚轮缩放，双击重新适应；右上角实时显示
  「方位 / 俯仰 / 距离」。
- 地面平铺半透明的地图纹理（自由=浅白、未知=浅灰、占据=深色），点云按分类或高度
  着色；点大小 1–8 px，与 2D 视图共用「显示点云 / 点大小 / 着色」设置。
- 地图按 `OccupancyGrid` 语义旋转铺放（原点与 +x/+y 轴用 RGB 三色标出），与保存的
  PGM 方向一致。
- 20k 点在 800×680 画布下重绘约 15 ms，拖拽时保持流畅；视图模式与点云设置写入
  QSettings，重启后恢复。

## 生产导航 / BBS 预设

`bw_fastlio_nav2/launch/generate_nav2_maps.launch.py` 已把调好的参数写成默认值，
一次生成两张图：导航用的 `mid360_pgo_csf` 和 BBS 重定位用的 `mid360_pgo_bbs`。
面板工具栏的「导航预设」「BBS 预设」分别套用这两组参数；保存出的 PGM 与 launch
直接运行的结果一致（输入 PCD、`poses_file` 相同的前提）。预设不会改动
`input_path` / `output_prefix` / `poses_file`。导航预设需要轨迹文件；选择 PCD
时已自动匹配，只有同目录找不到候选文件时才需手动指定。

| 参数 | 导航预设 | BBS 预设 | CLI 默认 |
| --- | ---: | ---: | ---: |
| `--classification-threshold` | 0.18 | 0.18 | 0.12 |
| `--outlier-min-neighbors` | 6 | 6 | 2 |
| `--occupied-radius` | 0 | 0 | 0.08 |
| `--obstacle-cluster-radius` | 0.10 | 0 | 0 |
| `--min-obstacle-component-cells` | 20 | 1 | 1 |
| `--free-radius` | 0.4 | 0.08 | 0.25 |
| `--free-mode` | raycast | euclid | euclid |
| `--free-max-offset` | 4 | 0 | 0 |
| `--free-islands` | enclosed | off | off |
| `--free-island-wall-ratio` | 0.4 | 0.5 | 0.5 |
| `--min-free-component-cells` | 100 | 0 | 0 |
| `--seal-mode` | free | off | off |

两张图共用其余参数：体素 0.08、布料 0.20、障碍高度窗 0.25–1.80 m、离群半径
0.20 m、分辨率 0.05、`--min-obstacle-neighbors 2`、`--padding 1`、
`--wall-bridge-length 0`（补墙默认关闭，见 launch 文件开头的说明）。

导航预设的核心是「先聚团、再删小块」：0.10 m 圆盘闭运算把同一物体的回波并成
实心团，随后删除聚团后仍小于 20 格的孤立块。BBS 预设反过来保留原始障碍层
（不聚团、不删块），因为 BBS 的扫描匹配距离场需要精确回波，而不是合并后的团；
它的自由层只做 0.08 m euclid 膨胀，且不封口。

## 墙体建图预设

新版 PGM 算法增加了「删除小于 N 格的 8 连通占据块」（`--min-obstacle-component-cells`），
配合 2 cm 体素、2.20 m 高度窗和关闭点级离群过滤，可以在保留整面墙的同时去掉地面
噪点。面板工具栏的「墙体预设」按钮一键设置这组参数（其余保持转换器默认值），
「复制 CLI」会得到与下面数值等价的命令（会显式列出全部默认值）：

```bash
ros2 run bw_fastlio_nav2 pcd_to_nav2_map \
  --input maps/pgo_session/map_consistent_005.pcd \
  --output-prefix maps/nav2/mid360_pgo_walls \
  --resolution 0.05 --voxel-size 0.02 --cloth-resolution 0.20 \
  --min-height 0.25 --max-height 2.20 \
  --outlier-min-neighbors 0 --min-obstacle-neighbors 1 \
  --occupied-radius 0 --free-radius 0.25 --padding 0 \
  --min-obstacle-component-cells 15
```

用 `map_consistent_005.pcd` 实测：157397 点 → 694×242 栅格，27 个合格连通块，
9052 占据 / 30647 自由 / 128249 未知；节点与 CLI 的 PGM 字节完全一致。预设只覆盖
渲染相关参数，不会改动 `input_path` / `output_prefix`。

## 与命令行工具的关系

节点复用同一套 `csf_ground_segmentation.hpp` / `ground_segmentation.hpp`，因此
默认参数下 PGM 与 CLI 输出逐字节相同，YAML 除 `image:` 文件名外完全相同。
`occupied_thresh`、`free_thresh`、`frame_id` 仅节点有，CLI 不暴露。

## 排查

- `spdlog ... Read-only file system`：`~/.ros` 不可写，设置
  `export ROS_LOG_DIR=/tmp/roslog` 后重试。
- 参数被拒绝：节点对非法组合返回中文原因（如 `obstacle_max_height: 必须大于
  obstacle_min_height`），面板底部会显示该消息，数值自动回退到上一有效值。
- 渲染很慢：先降「体素边长」或提高分辨率（0.05 → 0.10）；单次渲染耗时见状态栏。
