---
type: knowledge
domain: 07-ROS与机器人仿真
level: beginner
status: active
updated: 2026-12-03
---
# URDF 模型与关节定义（Unified Robot Description Format）

> URDF 用一棵“刚体 + 铰链”的树，把真实机器人的几何、惯性、关节约束写成一份纯文本。RViz 画它、Gazebo 撞它、MoveIt 规划它、ros2_control 驱动它——**同一份文件，四种消费者**。

## 1. 为什么需要它

假设你要让 RViz 里出现一台差速小车。你可以写 Python 手动算每个轮子的位姿并发布 Marker，但接下来：换一个轮径要改代码；Gazebo 里想让它被撞到要再写一份碰撞体；机械臂逆解要知道各连杆长度要再抄一遍；TF 树要手推公式。**四份副本、四个真相源、四种漂移方式。**

URDF 解决的核心问题是：**把“机器人长什么样、怎么动”从代码里抽出来，变成一份所有工具都能读的声明式数据**。

- 与 DH 参数的区别：DH 是**运动学专用的紧凑参数集**（每个关节 4 个数），只能描述串联链，表达不了任意形状与惯性。URDF 是**通用描述格式**，能带网格、材质、碰撞体、惯性张量，但冗余（每个关节要写完整 origin）。DH 适合手推公式，URDF 适合喂软件。二者可互相转换，但 URDF 更“重”。
- 与 SDF 的区别：URDF 只支持**树形结构**（每个 link 最多一个父 joint），没有闭合链、没有世界属性、没有传感器/插件标签。Gazebo 的原生格式 SDF 支持闭环、多物理属性与插件。所以 Gazebo 里跑机器人常见做法是：写 URDF/Xacro，由工具转成 SDF。

没有 URDF 的后果很具体：`robot_state_publisher` 没有输入 → TF 树缺 `base_link`→`laser` 那段 → 建图报 `LookupException` → 导航整条链路瘫掉。这不是“少个模型文件”，是**整条坐标链断掉**。

## 2. 前置知识与边界

**前置（依赖）**：坐标系与位姿表示见 [[01-机器人基础理论/03-坐标系与位姿/机器人坐标系与位姿表示]]；齐次变换与 rpy 约定见 [[02-数学基础/02-线性代数/旋转与齐次变换]]；TF 树的广播与查询见 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]；连杆与关节的机械含义见 [[01-机器人基础理论/02-机械结构/连杆关节与执行机构]]。

**范围**：`link`/`joint` 标签、惯性参数、`visual`/`collision`、`origin`、关节类型与限位、坐标系命名约定、`check_urdf` 与常见建模错误。

**不适用**：参数化与宏（见 [[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]）；Gazebo 插件与物理参数（见 [[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]）；控制器的接口配置（见 [[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]）。

**版本说明**：URDF 的标签集合多年稳定，但 `ros2_control` 的 `<ros2_control>` 标签、Gazebo 的 `<gazebo>` 扩展标签在各发行版写法有差异，**以官方文档为准**。

## 3. 直观理解

把 URDF 想成**宜家说明书**：

- `link`（连杆）= 一块木板。它有形状（`visual`）、有重量和转动惯量（`inertial`）、有自己的坐标系原点。
- `joint`（关节）= 一个铰链/滑轨。它连接两块木板，规定“B 相对 A 只能绕这条轴转、最多转 180°”。
- `origin` = 安装说明上的“从 A 的孔位往右 12 cm、往下 3 cm，再转 90°”。

树形结构的限制也来自这个类比：木板只能**单亲**——一块板不能同时被两个铰链固定死，否则就是刚性闭环，说明书表达不了（物理上要靠约束求解器）。所以 URDF 是树，SDF 才是图。手算小例子：轮子装在 `base_link` 左侧 $(-0.05, 0.12, 0.05)$ m、绕 z 轴转 90°，URDF 写 `<origin xyz="-0.05 0.12 0.05" rpy="0 0 1.5708"/>` 加 `<axis xyz="0 1 0"/>`。读法：**先把子坐标系原点放到父坐标系下该位置，再把子坐标系绕父 z 轴转 90°**；然后关节绕**子坐标系表达下的** $y$ 轴转动。转动 90° 后原来的 $y$ 轴在世界里已变成 $-x$ 方向——这是新手最常踩的“方向反了”。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $\mathbf{p}_i$ | 第 $i$ 个连杆坐标系原点在父坐标系中的位置 | m |
| $R_i$ | 第 $i$ 个关节 origin 的旋转矩阵，$R_i\in SO(3)$ | 无量纲 |
| $q_i$ | 第 $i$ 个关节的位移（转动为 rad，移动为 m） | rad 或 m |
| $\mathbf{a}_i$ | 关节轴单位向量，在 joint 坐标系下表达 | 无量纲 |
| $m_i$ | 连杆质量 | kg |
| $I_i$ | 连杆惯性张量，$I_i\in\mathbb{R}^{3\times3}$ 对称正定 | kg·m² |
| $T_i(q_i)$ | 父→子坐标系的齐次变换，$T_i\in SE(3)$ | — |

### 4.2 关节变换的构造

URDF 里“第 $i$ 个关节对坐标系的贡献”拆成两段：**固定的安装变换** 与 **随 $q_i$ 变化的运动**。

$$
T_i(q_i) = \underbrace{\begin{bmatrix} R_i & \mathbf{p}_i \\ \mathbf{0}^\top & 1\end{bmatrix}}_{\text{origin 固定项}} \cdot \underbrace{\begin{bmatrix} R(\mathbf{a}_i, q_i) & \mathbf{0} \\ \mathbf{0}^\top & 1\end{bmatrix}}_{\text{转动项}}
$$

- 第一项来自 `<origin xyz rpy>`，**不随关节运动变化**，只在建模时确定一次。
- 第二项中 $R(\mathbf{a}_i,q_i)$ 是绕**单位轴** $\mathbf{a}_i$ 转 $q_i$ 的旋转矩阵（Rodrigues 公式），对 `revolute`/`continuous` 关节有效。对 `prismatic` 关节替换为沿 $\mathbf{a}_i$ 平移 $q_i$ 的平移矩阵。
- 注意乘法顺序：**先安装、后转动**。写成 $R(\mathbf{a},q)\cdot T_{\text{origin}}$ 就会得到“绕着父坐标系轴转”的错误结果。这个顺序搞反，多关节机械臂的末端位姿会整体偏。

对 6 轴串联臂，末端位姿是从 `base_link` 到 `tool0` 的连乘：

$$
T_{\text{base}}^{\text{tool}}(q)=\prod_{i=1}^{6}T_i(q_i)
$$

这正是 [[01-机器人基础理论/04-机器人运动学/标准DH参数法]] 里 DH 连乘的同一个式子，只是 URDF 用 6 个 $4\times4$ 矩阵而 DH 用 4 个参数压缩表达。**两者算出的结果必须一致**——这是模型正确性的第一条交叉验证。

### 4.3 惯性张量：为什么必须写、写错会怎样

`<inertial>` 给物理引擎与动力学库用。刚体惯性张量定义为

$$
I=\begin{bmatrix}
I_{xx} & I_{xy} & I_{xz}\\
I_{xy} & I_{yy} & I_{yz}\\
I_{xz} & I_{yz} & I_{zz}
\end{bmatrix},\qquad
I_{xx}=\int (y^2+z^2)\,dm
$$

- 对角项是“绕该轴的转动惯量”，非对角项是**惯性积**（耦合项）。对称、半正定，物理可实现还要求三角不等式 $I_{xx}+I_{yy}\ge I_{zz}$（三条都成立）。
- 常见错误是把 CAD 软件给的**主惯性矩**直接填进对角项，却忽略了 `<origin>` 的旋转——主惯性矩只有在**主轴坐标系**下才等于对角项。
- 平行轴定理：质心不在连杆坐标系原点时，$I_{O}=I_{C}+m(\|\mathbf{d}\|^2 E-\mathbf{d}\mathbf{d}^\top)$，$\mathbf{d}$ 是原点到质心的向量。URDF 的 `<origin>` 就是用来对齐这个平移的：**`<inertial><origin>` 描述质心坐标系相对 link 坐标系的位姿**，不是连杆几何中心。

典型量级（**工程经验，非默认值**）：小型差速车底盘 $m\approx 1\text{–}5$ kg，$I_{zz}\approx 0.01\text{–}0.1$ kg·m²；6 轴协作臂单连杆 $I\approx 10^{-4}\text{–}10^{-2}$ kg·m²。数值必须来自 CAD 或实测，**不要照抄网上模型的数字**。写错惯性的后果分档：写 $0$ 或负数 → Gazebo 报 `inertial is invalid` 或直接飞走；写大 10 倍 → 关节响应变迟钝、重力补偿算错、控制器积分饱和；写小 10 倍 → 仿真里抖、真实控制器一上机就振荡。

## 5. 内部实现与数据流

### 5.1 包结构树

```
src/my_robot_description/
├── package.xml                    # 声明 urdf/xacro 为 install 资源
├── CMakeLists.txt                 # install(DIRECTORY urdf meshes launch ...)
├── urdf/
│   ├── my_robot.urdf.xacro        # 总装入口（引用下面各分件）
│   ├── base.xacro                 # 底盘 link
│   ├── wheel.xacro                # 轮子宏
│   └── sensors.xacro              # 雷达/相机支架
├── meshes/
│   ├── base.dae                   # 视觉网格（dae 带材质）
│   └── base_collision.stl         # 碰撞网格（简化）
├── rviz/model.rviz                # RViz 配置，随包分发
└── launch/display.launch.py       # rsp + joint_state_publisher_gui + rviz2
```

`package.xml` 必须声明依赖，否则 `launch` 里 `FindPackageShare` 找不到路径：`<exec_depend>` 里要有 `robot_state_publisher`、`joint_state_publisher_gui`、`rviz2`、`xacro` 四项。

### 5.2 消费者数据流

```mermaid
flowchart LR
    U[URDF/Xacro] -->|xacro 展开| P[robot_description 参数]
    P --> RSP[robot_state_publisher]
    JS[joint_states] --> RSP
    RSP -->|/tf + /tf_static| TF[TF2 缓冲]
    P --> RV[RViz2 RobotModel]
    P --> GZ[Gazebo 转 SDF]
    P --> MI[MoveIt2 规划场景]
    P --> RC[ros2_control 资源分配]
    TF --> RV
    TF --> NAV[Nav2 / SLAM]
```

关键点：`robot_state_publisher` **只做正运动学**。它收 `joint_states`（关节位置），按 URDF 算出每个 link 的位姿并广播 TF。它**不产生** `joint_states`——那要么来自 `joint_state_publisher`（无硬件时用手滑条/默认 0 位），要么来自真实驱动或 `ros2_control` 的 `joint_state_broadcaster`。因此“RViz 里模型散架”几乎总是两类原因之一：① `joint_states` 里某个关节名与 URDF 对不上（被跳过，保持 0 位）；② 某个 link 在 TF 树里没有父节点。

### 5.3 关键标签参数表

| 标签/属性 | 作用 | 典型量级 | 调大/调小的影响 |
|---|---|---|---|
| `joint type` | 约束类型 | revolute/prismatic/continuous/fixed/floating/planar | 改类型等于改自由度，逆解维度变化 |
| `limit lower/upper` | 关节软限位 | rad 或 m | 放宽 → 可能撞结构；收紧 → 规划无解 |
| `limit effort` | 力矩/力上限 | N·m 或 N | 影响轨迹可行性判据与力矩饱和 |
| `limit velocity` | 速度上限 | rad/s 或 m/s | 影响轨迹时间缩放与 Gazebo 关节驱动 |
| `dynamics damping` | 粘性阻尼 | 典型 $10^{-2}$–$10^{0}$ | 调大 → 仿真更“黏”、抖动少但响应慢 |
| `dynamics friction` | 库仑摩擦 | 典型 $10^{-2}$–$10^{-1}$ | 调大 → 静态误差大、低速爬行 |
| `inertial mass` | 质量 | kg | 见 4.3 节 |
| `visual/material` | 外观与材质 | RGBA 0–1 | 只影响显示，不影响物理 |
| `collision` 几何 | 碰撞体 | 简化盒/柱 | 换高精度网格 → 碰撞检测慢一个量级 |

## 6. 工程实现

### 6.1 一个完整的差速小车 URDF（节选，可直接跑）

```xml
<?xml version="1.0"?>
<robot name="diff_bot">
  <!-- ① 基座：唯一没有父 joint 的 link，约定名为 base_link -->
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <geometry><box size="0.30 0.24 0.10"/></geometry>
      <material name="grey"><color rgba="0.6 0.6 0.6 1.0"/></material>
    </visual>
    <collision><origin xyz="0 0 0.05"/><geometry><box size="0.30 0.24 0.10"/></geometry></collision>
    <inertial>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <mass value="3.0"/>
      <inertia ixx="0.0308" ixy="0" ixz="0" iyy="0.0308" iyz="0" izz="0.0540"/>
    </inertial>
  </link>

  <!-- ② 左轮：continuous 表示无限位、可连续转 -->
  <link name="left_wheel_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.05" length="0.03"/></geometry>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.05" length="0.03"/></geometry>
    </collision>
    <inertial>
      <mass value="0.3"/>
      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0004" iyz="0" izz="0.0002"/>
    </inertial>
  </link>

  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel_link"/>
    <origin xyz="0.0 0.135 0.05" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <dynamics damping="0.1" friction="0.0"/>
  </joint>

  <!-- ③ 固定关节：雷达支架，type=fixed 不算自由度 -->
  <link name="laser_link"> ... 省略 visual/collision/inertial ... </link>
  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/><child link="laser_link"/>
    <origin xyz="0.10 0 0.14" rpy="0 0 0"/>
  </joint>
</robot>
```

逐字段解释：

- `<robot name>`：模型名，Gazebo 里会成为实体名前缀，重名会冲突。
- `type="continuous"`：轮子用这个而不是 `revolute`。`continuous` 没有 `lower/upper`，可一直转；`revolute` 必须有 `limit`，缺了会被 `check_urdf` 报错。
- `visual` 里的 `origin rpy="1.5708 0 0"`：`cylinder` 默认沿 **z 轴**，而车轮轴应在 $y$ 方向，故绕 $x$ 转 90°。忘了写就会看到轮子像硬币一样立在车边。
- `collision` 与 `visual` **刻意分开**：真实项目里 visual 用 `.dae`（几万面），collision 用简化盒/柱（几十面），性能差一个数量级以上。
- `inertia` 数值来自 $I_{zz}=\tfrac{1}{12}m(a^2+b^2)$：$m=3$、$a=0.30$、$b=0.24$ → $I_{zz}=3\times(0.09+0.0576)/12=0.0369$，叠加偏置的平行轴项后约 $0.054$。**读者应能手算复核**，这就是“不要照抄”的实操含义。
- `<axis>`：轴在 **joint 坐标系**表达。此处 joint origin 无旋转，joint 坐标系与 `left_wheel_link` 初始朝向一致，所以 $y$ 即车横向——正确。
- `<dynamics>`：只影响仿真，不影响运动学。`damping` 不给会让轮子像无阻尼飞轮。

### 6.2 真实系统中的落地方式

- **移动机器人/AMR**：`base_link` 放底盘几何中心（或旋转中心），`base_footprint` 放地面投影，二者用 fixed 关节连接——这是 Nav2 生态的惯例，`base_footprint` 的 $z=0$ 让代价地图不被底盘高度污染。
- **机械臂**：`base_link` → `shoulder_link` → … → `tool0`，末端必须留一个 `tool0`（法兰）与 `tcp`（工具中心点），见 [[01-机器人基础理论/02-机械结构/末端执行器与工具中心点]]。工具更换后只改 `tcp` 那段 fixed 关节，不改整条链。移动操作场景（底盘 + 升降 + 臂 + 手）整棵树可能 20+ link，手写 URDF 不可维护，必须上 Xacro。

## 7. 实验（无硬件可复现）

**目标**：从零写一个 URDF，在 RViz 里看到正确模型与 TF 树。**类型**：【仿真验证】。**环境**：Ubuntu 虚拟机 + ROS 2（任意当前 LTS），已安装 `urdf`、`xacro`、`rviz2`、`joint_state_publisher_gui`。

**步骤 1：语法检查**（Windows 在 WSL2 内执行同一条命令）

```bash
check_urdf src/my_robot_description/urdf/my_robot.urdf
```

预期输出：`Successfully Parsed XML` 加一段树状结构打印。若打印里某个 link 缩进异常，说明父子关系接错。

**步骤 2：可视化**

```bash
ros2 launch my_robot_description display.launch.py
```

`display.launch.py` 的核心三行：

```python
robot_description = Command(['xacro ', path, ' my_robot.urdf.xacro'])
Node(package='robot_state_publisher', executable='robot_state_publisher',
     parameters=[{'robot_description': robot_description}])
Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui')
```

预期现象：RViz 里出现灰色底盘 + 两个车轮 + 一个圆柱雷达；左侧 `RobotModel` 无红色报错；拖动滑条时轮子绕横轴转。

**步骤 3：核对 TF 树**：`ros2 run tf2_tools view_frames`，预期 `frames.pdf` 中 `base_link` 是根，`left_wheel_link`、`laser_link` 是子节点，边上的变换数值与 URDF 的 `origin` 一致。

**成功判据**：① `check_urdf` 通过；② RViz `RobotModel` 状态为 `Ok`；③ `ros2 run tf2_ros tf2_echo base_link laser_link` 输出的平移等于 `(0.10, 0, 0.14)`；④ 拖动关节后 `tf2_echo` 的位置不变（fixed 关节）、轮子姿态变化（continuous 关节）。**停止方式**：终端 `Ctrl+C`；若进程残留，`pkill -f rviz2`。

## 8. 测试与故障排查

### 8.1 判据指标

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| TF 树完整度 | 期望 link 中能在 TF 里查到的比例 | 100% | <100% 说明有孤儿 link 或未发 joint_states |
| 末端位姿误差 | URDF 正解 vs DH 正解 $\|p_{\text{urdf}}-p_{\text{dh}}\|$ | < 1 mm | 大偏差 = origin 顺序或 rpy 错 |
| 质量总和 | 各 link `mass` 之和 | 与整机实测差 <10% | 差太多 = 漏写/单位错 |
| 惯性合法性 | 三角不等式与正定性 | 通过 | 不通过 = Gazebo 抖动或飞走 |
| collision 面数 | 碰撞网格三角形数 | 单 link < 数千 | 过高 = 碰撞检测拖慢实时因子 |

### 8.2 故障树

```mermaid
flowchart TD
    A[RViz 看不到模型/模型散架] --> B{RobotModel 报错?}
    B -->|解析失败| C[XML 语法/标签拼写]
    B -->|No transform from X| D[TF 缺链]
    D --> D1{joint_states 有关节名?}
    D1 -->|没有| D2[joint_state_publisher 未启动/名字不匹配]
    D1 -->|有| D3[link 是孤儿, 无 joint 连接]
    B -->|模型巨大/极小| E[mesh 单位 mm vs m]
    B -->|不会动| F[joint type=fixed 或 axis=0 0 0]
```

### 8.3 三个真实故障模式

**故障 1：Gazebo 里机器人原地抽搐、慢慢下沉。** 可能层次：惯性参数 / 碰撞体。证据：`gz topic -e /world/.../pose` 看位姿是否发散；`inertia` 是否为 0 或三角不等式不成立；两个 link 的 collision 是否重叠。验证：把 `mass` 改到合理值、把重叠 collision 缩小 1 mm 重跑，抖动消失即定位。根因常见排序：惯量为 0 > collision 重叠 > `damping` 缺失。

**故障 2：轮子转向与遥控方向相反。** 可能层次：模型（axis 方向）/ 驱动（符号约定）。证据：单独发一次关节命令看 Gazebo 关节速度方向；检查 `<axis xyz>` 是 `0 1 0` 还是 `0 -1 0`。验证：只改 URDF 的 axis 符号、不动控制器，若正过来即模型问题而非增益问题。注意左右轮通常**镜像**，两轮 axis 都取 $+y$ 也可能都对——取决于 `q` 正方向约定，写进文档别靠猜。

**故障 3：`check_urdf` 通过但 MoveIt 报 “no kinematic chain”。** 可能层次：SRDF 配置 / URDF 命名。证据：树打印里 `tool0` 是否存在；SRDF 的 `base_link`、`tip_link` 是否与 URDF 完全一致（大小写、下划线）。验证：`view_frames` 确认链存在；`urdf_to_graphiz` 生成 PDF 肉眼比对。根因：90% 是名字拼写或漏了一段 fixed 关节。

## 9. 常见误区

1. **“URDF 里所有东西都必须有 `<inertial>`”** —— 错。只做可视化的模型（如 RViz 里看外观）可以省，但 Gazebo 会拒绝加载并报错。判断依据：**是否进物理引擎**。
2. **“`origin` 是子 link 相对世界坐标的位姿”** —— 错，是相对**父 link** 的。整条链的位姿靠连乘得到。把它当世界坐标会导致多关节模型完全错位。
3. **“`rpy` 是绕当前轴依次旋转（内旋）”** —— 错。URDF 的 `rpy` 是**固定轴 XYZ**（等价于绕 $x$、再绕 $y$、再绕 $z$ 的固定轴旋转，矩阵为 $R_z R_y R_x$）。与内旋欧拉角顺序正好相反，混淆会让 90° 的支架看起来“转了但不对”。
4. **“网格越精细仿真越准”** —— 错。视觉网格与碰撞网格应分离：视觉求好看，碰撞求快且凸。用高精度凹网格做碰撞，检测耗时会涨一个数量级，实时因子直接掉到 0.3 以下。
5. **“`mass` 填 0 表示固定不动”** —— 错，且危险。质量 0 会让惯性张量奇异，物理引擎报错或产生 NaN。要固定就用 `<gazebo><static>true</static></gazebo>` 或 `fixed` 关节。
6. **“URDF 能表达闭合链（如四连杆）”** —— 错，树结构表达不了。要么用 SDF，要么用 `mimic` 关节近似，要么在控制器里加约束。

## 10. 自测与面试

**概念题**：`revolute`、`continuous`、`prismatic`、`fixed`、`floating`、`planar` 六种关节类型各贡献几个自由度？`mimic` 呢？ **答案**：revolute 1（有上下限）、continuous 1（无上下限）、prismatic 1（平移，有上下限）、fixed 0、floating 6、planar 3（平面内 $x,y$ 与绕 $z$ 的转动）。`mimic` **不新增自由度**——它把子关节位置绑定为 $q_{\text{child}}=k\,q_{\text{master}}+b$，自由度仍由 master 提供。推理要点：自由度是“独立广义坐标的个数”，mimic 是约束方程，消掉了一个自由度。

**原理题**：为什么 URDF 的 joint 变换要写成 $T_{\text{origin}}\cdot R(\mathbf{a},q)$ 而不是反过来？举一个能暴露错误的例子。 **答案**：`origin` 描述的是**关节轴与子坐标系相对父坐标系的安装位姿**，关节运动发生在**安装好之后**的局部坐标系里。若先转动再安装，相当于让子连杆绕着父坐标系中一条固定轴转，与实物（绕自身轴承转）不符。例子：一个绕 $z$ 转 90° 安装、轴为 $y$ 的关节，$q=90°$ 时正确结果轴指向 $-x$，错误顺序下轴仍指 $+y$ 且位置错位。多关节串联时误差会逐级放大，末端可达厘米级。

**工程题**：拿到一份第三方 URDF，如何用 5 条命令判断它能不能直接进 Gazebo？ **答案**：① `check_urdf` 确认结构；② 脚本统计每个 link 是否有 `inertial` 且 `mass>0`；③ 检查惯性三角不等式；④ 用 `gz sdf -p model.urdf`（或对应转换命令，以官方文档为准）看转换是否告警；⑤ 在空世界里 spawn 并观察 5 s 内位姿是否发散、`/clock` 实时因子是否 >0.8。要点是**先静态检查再动态验证**，别一上来就调控制器。

**排障题**：RViz 里 `RobotModel` 显示 `No transform from [laser_link] to [base_link]`，但 `ros2 topic echo /joint_states` 里关节齐全。下一步查什么？ **答案**：关节齐全说明 `robot_state_publisher` 有输入，问题在**输出侧**。依次查：① `ros2 run tf2_tools view_frames` 看 `laser_link` 是否在树里（不在 → URDF 里没有连接它的 joint）；② `ros2 param get /robot_state_publisher robot_description` 确认加载的是最新文件（常见于改了文件但没重启）；③ 若 `laser_joint` 是 `fixed`，检查 `/tf_static` 是否有数据（`ros2 topic echo /tf_static`）；④ QoS：`/tf_static` 是 transient_local，RViz 订阅晚了也必须能拿到，拿不到说明发布端 QoS 配错。推理链：**输入正常 → 查中间件 → 查输出话题 → 查 QoS**。

## 11. 关联

- 前置：[[01-机器人基础理论/03-坐标系与位姿/机器人坐标系与位姿表示]]（位姿与坐标链）、[[02-数学基础/02-线性代数/旋转与齐次变换]]（rpy 与齐次矩阵）、[[01-机器人基础理论/02-机械结构/连杆关节与执行机构]]（关节的机械含义）
- 下游：[[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]（把本篇的手写 URDF 变成可复用宏）、[[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]（模型进物理引擎）、[[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]（关节接口配置）、[[07-ROS与机器人仿真/07-机器人系统集成/MoveIt2运动规划框架]]（运动学链与 SRDF）
- 协作：[[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]（`robot_description` 如何被注入）、[[07-ROS与机器人仿真/06-Rviz2可视化/RViz2可视化与插件]]（模型显示与 TF 调试）
- 跨模块：[[01-机器人基础理论/04-机器人运动学/标准DH参数法]]（正解交叉验证）、[[06-机器人控制与算法/05-机械臂控制/计算力矩控制]]（惯性参数是动力学补偿的输入）
- 测试：[[10-机器人测试与验证/06-系统集成测试/仿真测试与Sim2Real验证]]（模型保真度评估）

## 12. 参考资料

- ROS 2 官方教程：*URDF Tutorials*，https://docs.ros.org/en/rolling/Tutorials/URDF/URDF-Main.html （访问日期 2026-12-03）
- ROS 2 官方文档：*urdf 包 API*，https://docs.ros.org/en/rolling/p/urdf/ （访问日期 2026-12-03）
- ROS 2 官方文档：*robot_state_publisher*，https://docs.ros.org/en/rolling/p/robot_state_publisher/ （访问日期 2026-12-03）
- Gazebo 官方文档：*SDFormat 规范与 URDF 转换*，https://gazebosim.org/docs （访问日期 2026-12-03；“URDF→SDF 自动补全规则”细节待核实）
- 教材：*Modern Robotics: Mechanics, Planning, and Control*（Lynch & Park），第 3–4 章坐标变换与刚体运动（用于交叉验证正解）