# Pro 机器人 URDF 模型

`bw_pro_description` 是一个 ROS 2 URDF 描述包，包根目录即本仓库根目录，用于在 RViz2 中加载和查看 Pro 机器人的不同形态。项目当前提供 pro_1_0 和 pro_2_0 两种显示模型，并通过 `joint_state_publisher_gui` 的滑动条控制模型中可运动的关节。

## 目录结构

```text
bw_pro_description/               # 仓库根目录即 ROS 2 包根目录
├── README.md                     # 项目说明文档
├── CMakeLists.txt                # CMake 构建和资源安装配置
├── package.xml                   # ROS 2 包信息及运行依赖
├── .gitignore                    # Git 忽略规则
├── rviz/
│   ├── pro_1_0.rviz              # Pro 1.0 RViz2 显示配置
│   └── pro_2_0.rviz              # Pro 2.0 RViz2 显示配置
├── launch/
│   └── display.launch.py         # 启动 URDF、关节控制 GUI 和 RViz2
├── urdf/
│   ├── pro_1_0.urdf              # Pro 1.0 模型
│   ├── pro_2_0.urdf              # Pro 2.0 完整分辨率模型
│   ├── pro_2_0_fast.urdf         # Pro 2.0 默认快速加载模型
│   └── pro_2_0.xacro             # Pro 2.0 原始 Xacro 形式
└── meshes/
    ├── 1.0/                      # Pro 1.0 使用的 STL 模型文件
    ├── 2.0/                      # Pro 2.0 完整分辨率 STL 模型文件
    └── 2.0_fast/                 # Pro 2.0 快速加载 STL 模型文件
```

其中，日常使用主要涉及 `urdf/`、`meshes/`、`launch/` 和 `rviz/`。当前目录为未编译的源码状态，不包含 `colcon` 编译产物。执行 `colcon build` 后，包根目录会自动生成：

```text
build/                          # colcon 编译中间文件
install/                        # 编译后的安装空间
log/                            # colcon 编译日志
```

## 模型形态

| `robot_model` | 形态 | 说明 |
| --- | --- | --- |
| `pro_1_0` | Pro 1.0 | 双臂 14 关节模型，保留零位姿 `base_footprint -> pelvis` 固定变换 |
| `pro_2_0` | Pro 2.0 | 默认为快速加载模型，使用 `use_high_resolution:=true` 切换完整分辨率模型 |

Pro 2.0 同时保留三份模型文件：

- `urdf/pro_2_0.urdf`: 完整分辨率 URDF，引用 `meshes/2.0/`。
- `urdf/pro_2_0_fast.urdf`: 默认快速加载 URDF，引用 `meshes/2.0_fast/`。
- `urdf/pro_2_0.xacro`: 原始 Xacro 形式。

`pro_2_0.urdf` 与 `pro_2_0_fast.urdf` 除 mesh 路径外完全一致。所有模型只使用 `package://bw_pro_description/` 资源 URI，型号迁移不得修改既有关节名称、父子关系和控制契约。

## 坐标系与单位规范 (REP 103)

新增或修改模型时, 遵循 [REP 103: Standard Units of Measure and Coordinate Conventions](https://www.ros.org/reps/rep-0103.html). 将以下约定用于模型维护和 ROS 接口接入, 不将本节视为现有模型已逐项通过合规验证的声明.

### 单位与轴向

- 使用 SI 单位: 长度和移动关节位移用 m, 角度和旋转关节位置用 rad, 质量用 kg, 时间用 s; 线速度用 m/s, 角速度用 rad/s, 转动惯量用 kg·m².
- 所有坐标系必须为右手系. 机体参考坐标系采用 X 向前, Y 向左, Z 向上; 左右方向以机器人自身为准, 不以观察者视角为准.
- 区分机体参考坐标系与关节局部坐标系. 局部坐标系随运动链旋转, 不要求每个关节的轴始终与机体轴平行; 左右臂均保持右手系, 不使用负缩放或单轴镜像构造左手系.
- 如接入相机光学坐标系, 使用明确的 `_optical` 后缀, 采用 Z 向前, X 向右, Y 向下, 并通过显式变换连接到机体坐标系.

### 旋转与关节正方向

- roll, pitch, yaw 分别表示绕固定 X, Y, Z 轴的旋转, 正方向均遵循右手定则. 对 X 前/Y 左/Z 上的机体坐标系, 正 yaw 将前方转向左方, 从上方向下看为逆时针.
- 按 URDF 语义解释 `origin xyz/rpy`: 描述关节零位时关节坐标系相对父 link 的位姿; `rpy` 使用 rad 和固定轴 X/Y/Z 顺序. 不将局部旋转误当成机体坐标下的旋转.
- 按关节局部坐标系解释 `axis xyz`, 方向向量保持单位长度. 旋转关节正值表示绕该轴按右手定则旋转, 移动关节正值表示沿该轴移动; 不按世界坐标或关节名称猜测正方向.
- 核对左右同名关节时, 先将局部轴变换到同一参考坐标系再比较. REP 103 不要求左右关节的 `axis` 数值相同; 如项目要求统一 roll/pitch/yaw 语义, 明确记录局部轴, 零位和正方向的对应关系.
- 硬件编码器, CAD 源坐标或上层接口采用不同单位/方向时, 在明确的转换边界记录并处理. 不用未说明的角度负号或额外旋转掩盖模型坐标定义差异.

### 本仓库维护约束

- 保留 Pro 1.0 的 `base_footprint -> pelvis` 与 Pro 2.0 的 `base_footprint -> base_link -> base_body_link` 既有父子关系和关节名称. Pro 2.0 的 `base_link_body_joint` 包含绕 Z 轴的固定旋转, 不将 `base_body_link` 的 CAD 局部轴直接当作 `base_link` 的机体轴.
- 维护 Pro 2.0 时, 同步核对 `urdf/pro_2_0.urdf`, `urdf/pro_2_0_fast.urdf` 与 `urdf/pro_2_0.xacro` 的零位变换和关节轴; 快速模型与完整模型只允许 mesh 资源差异.
- 如经确认需要重定义局部坐标系, 同步核对相邻关节变换, `axis`, `visual/collision/inertial` 的位姿, 惯性张量及控制接口映射. 不仅旋转 mesh 或反转单个轴来获得表面一致的显示效果.

## 编译程序

进入工作区并加载 ROS 2 环境：

```bash
cd bw_pro_description
source /opt/ros/humble/setup.zsh
```

编译 `bw_pro_description` 功能包：

```bash
colcon build --packages-select bw_pro_description --symlink-install
```

编译完成后加载当前工作区环境：

```bash
source ./install/setup.zsh
```

每次打开新的终端，都需要重新执行以下命令：

```bash
source /opt/ros/humble/setup.zsh
source ./install/setup.zsh
```

## 清理编译文件

如需恢复到仅保留源码的状态，在工作区根目录执行：

```bash
rm -rf build install log
```

清理后 `build/`、`install/` 和 `log/` 不可直接恢复，但它们都是可再生成的编译产物。重新执行“编译程序”中的命令即可生成。

## 运行程序

不指定形态时，默认加载 `pro_2_0` 快速加载模型：

```bash
ros2 launch bw_pro_description display.launch.py
```

指定模型形态时使用 `robot_model` 参数：

```bash
ros2 launch bw_pro_description display.launch.py robot_model:=pro_1_0
ros2 launch bw_pro_description display.launch.py robot_model:=pro_2_0
```

加载 Pro 2.0 完整分辨率模型：

```bash
ros2 launch bw_pro_description display.launch.py robot_model:=pro_2_0 use_high_resolution:=true
```

启动后会打开 RViz2 和关节控制窗口。可以通过关节控制窗口中的滑动条调整当前形态所包含的可运动关节。

## 可选启动参数

不启动关节控制 GUI：

```bash
ros2 launch bw_pro_description display.launch.py robot_model:=pro_1_0 gui:=false
```

不启动 RViz2：

```bash
ros2 launch bw_pro_description display.launch.py robot_model:=pro_1_0 use_rviz:=false
```

同时关闭 GUI 和 RViz2，仅启动模型发布节点：

```bash
ros2 launch bw_pro_description display.launch.py robot_model:=pro_1_0 gui:=false use_rviz:=false
```

使用任意绝对路径的 URDF 或 Xacro 覆盖 `robot_model` 解析结果：

```bash
ros2 launch bw_pro_description display.launch.py model:=/absolute/path/model.urdf
```

指定其他 RViz2 配置：

```bash
ros2 launch bw_pro_description display.launch.py rviz_config:=/absolute/path/config.rviz
```

## 修改模型后注意事项

- 所有模型文件统一由 `xacro` 解析，修改后确认仍使用 `package://bw_pro_description/` 资源 URI。
- 修改 mesh 后建议先完全关闭已运行的 RViz2，再重新启动，避免继续显示缓存中的旧模型。
- 更新模型后重新执行 `colcon build --packages-select bw_pro_description --symlink-install` 并重新加载工作区环境。

## 开源协议

本项目使用 MIT License，条款见仓库根目录 `LICENSE`。
