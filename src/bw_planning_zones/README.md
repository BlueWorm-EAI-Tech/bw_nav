# 多边形禁行区

启用的区域是全局规划硬障碍。掩膜覆盖的已知格子设为 `254`（`LETHAL_OBSTACLE`）；未知格 `255` 保持原样，现有全局规划也不允许穿过未知格。有可行路线时绕行，不会因无路可绕而穿区。若机器人在区内，区内起点无法正常规划出区；可先移到区外再继续导航。若目标紧贴禁行区边缘，规划器可能按现有目标容差返回区外的近似终点。

掩膜不进入局部代价地图、控制或脱困链路，且在全局膨胀层之后叠加，不会自动预留车身净空。需要保证车体与区域边界的间距时，应在绘制时留出余量。旧版 `cost: 252` 配置仍可直接加载，其中启用的区域也立即按硬障碍处理；下次保存修改时将写为 `cost: 254`。

## 编辑地图

在已加载工作区环境的终端运行：

```bash
ros2 run bw_planning_zones planning_zone_editor --map /path/to/map.yaml
```

用导航启动时的 `map_yaml`，不是用于重定位的 BBS 地图。可省略 `--map`，从窗口选择地图。滚轮缩放，右键或中键拖动地图。点击「＋ 区域」后逐点画边界，点击首点或按 Enter 闭合；退格撤销最后一个未闭合顶点，Esc 取消。选中区域可拖动顶点、重命名、禁用或删除；凹多边形有效，自交轮廓无效。

导航未运行时使用「离线保存」，配置默认写入与地图 YAML 同目录的 `<地图名>.planning_zones.yaml`。当前地图的区域服务可用时，使用「提交修改」；提交后红色填充在导航自带 RViz 中显示，新代价在后续全局地图更新和重规划时使用。原始 PGM 不会被改写。

如果线上区域已被其他客户端修改，编辑器会保留草稿并停用提交；可通过「读取当前」确认放弃草稿并加载线上配置。如果提交未收到响应，先用「读取当前」核对结果再重试。

导航 launch 可通过 `planning_zones_file:=/path/to/existing.planning_zones.yaml` 绑定已有配置。编辑器离线打开该配置使用 `--map /path/to/map.yaml --zones-file /path/to/existing.planning_zones.yaml`。

只运行区域服务、不启动导航或底盘时：

```bash
ros2 launch bw_planning_zones planning_zones.launch.py map_yaml:=/path/to/map.yaml
```

## 导出带标记的彩色 PNG

在右侧「PNG 点位」勾选「地图点选」，用鼠标左键连续添加点位，按 Esc 退出点选。也可以点击「按坐标添加」，在 `map` 坐标系下以米为单位输入坐标，每行一个 `x, y`。两种方式添加的点都会立即以绿色菱形显示，可撤销最后一个点或清空。点位只在当前编辑会话中用于导出，不随禁行区保存或提交，切换地图时会清空。例如：

```text
1.25, -0.50
2.00,  3.75
```

闭合正在绘制的区域后，点击工具栏「导出 PNG」。可选用红色填充当前**已启用**的禁行区（包括未提交的草稿），并用蓝色十字分别标记 `map` 坐标系的 `(0, 0)` 和 YAML 的 `origin`（图像左下角）。`(0, 0)` 在图外时跳过。所有已添加点位用绿色菱形标记；与禁行区重叠时标记画在红色填充上方。

导出会生成同名的 `.png` 和 `.yaml`。PNG 保持原图宽高，不受窗口缩放或平移影响；YAML 中的分辨率、原点、占用阈值等字段保持不变，`image` 指向新的 PNG。原地图和禁行区配置不受影响。**彩色图用于查看或分享，不建议作为导航底图**：地图服务器会按像素亮度解释占用状态，而不会识别标注的含义。

## 程序化编辑

默认服务命名空间是 `/planning_zones`。服务类型由 `bw_interface` 提供：

| 服务 | 作用 |
| --- | --- |
| `list` | 获取地图标识、修订号及所有区域 |
| `create` | 新建区域；未指定 ID 时由服务端生成 |
| `delete` | 按 ID 删除区域 |
| `update` | 按 ID 替换完整定义 |
| `set_enabled` | 按 ID 启用或禁用 |
| `replace_all` | 原子替换全部区域；空列表为清空 |
| `reload` | 重新读取当前服务端绑定的配置，不接受其他路径 |

请求使用 `map` 坐标系的米制顶点，`z=0`。修改请求携带 `map_id` 和 `expected_revision`；遇到 `REVISION_CONFLICT` 时重新查询并确认编辑内容。`success=true` 表示已提交，`published=true` 表示发布调用已成功，不代表规划器已经使用该版本。

以下脚本演示创建后按 ID 删除；测试前先修改坐标，使其位于当前地图内：

```python
import rclpy
from bw_interface.msg import PlanningZone
from bw_interface.srv import CreatePlanningZone, DeletePlanningZone, ListPlanningZones
from geometry_msgs.msg import Point

rclpy.init()
node = rclpy.create_node('zone_example')

def call(name, service, request):
    client = node.create_client(service, '/planning_zones/' + name)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError(f'Service unavailable: {name}')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    result = future.result()
    if result is None or not result.success:
        raise RuntimeError(result.message if result else 'Request timed out; query state before retry')
    return result

try:
    state = call('list', ListPlanningZones, ListPlanningZones.Request())
    result = call('create', CreatePlanningZone, CreatePlanningZone.Request(
        map_id=state.map_id, expected_revision=state.revision,
        zone=PlanningZone(name='Example', enabled=True,
                          vertices=[Point(x=0.0, y=0.0), Point(x=1.0, y=0.0), Point(x=1.0, y=1.0)])))
    call('delete', DeletePlanningZone, DeletePlanningZone.Request(
        map_id=result.map_id, expected_revision=result.revision, id=result.id))
finally:
    node.destroy_node()
    rclpy.shutdown()
```
