---
type: system
domain: 07-ROS与机器人仿真
level: beginner
status: active
updated: 2026-12-03
---
# RViz2 可视化与插件（RViz2 Displays and Plugins）

> RViz2 是 ROS 2 的“示波器 + 地图 + 3D 视图”。它不产生数据，只订阅数据并按坐标系把它画出来。**90% 的“看不见”问题不是 RViz 的 bug，而是 Fixed Frame、TF 或 QoS 的问题。**

## 1. 为什么需要它

调试机器人时，日志告诉你“算法输出了一个位姿”，但你要判断的是“这个位姿在世界上对不对”。数字看不出“偏移 20 cm”，3D 视图一眼就能看出。RViz2 解决的核心问题是：**把多路异构数据（点云、图像、TF、路径、Marker）在同一坐标系下对齐显示**。

RViz2 与相邻工具的分工：

- **Gazebo**：有物理、有时钟，是“仿真器”。RViz 是“观察器”，没有物理、没有时钟，只有订阅与渲染。
- **rqt_plot / PlotJuggler**：画二维曲线（数值随时间）。RViz 画空间量（位姿、几何）。
- **rqt_image_view**：看单路图像。RViz 能把图像与点云/位姿叠在同一个时间视图里。

没有统一可视化工具的后果：你要写一堆临时脚本发 `Marker`、手工叠时间戳、靠猜判断坐标系是否一致——**调试效率下降一个数量级，而且结论不可复现**。

## 2. 前置知识与边界

**前置（依赖）**：TF 树与 `lookup_transform` 见 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]；话题与消息类型见 [[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]；QoS 兼容性见 [[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]；`rviz2` 的启动参数注入见 [[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]。

**范围**：常见 Display 类型、Fixed Frame 语义、`RobotModel`/`TF`/`LaserScan`/`PointCloud2`/`Image`/`Marker` 的用法、配置保存与复用、自定义面板插件的基本结构、性能调优、“看不见”的排查路径。

**不适用**：`ros2 topic` 命令行工具的完整用法；Gazebo GUI 的操作；三维重建与渲染管线细节。RViz 的插件 API 与配置文件版本字段在各发行版有差异，**以官方文档为准**。

## 3. 直观理解

把 RViz2 想成**一台多通道示波器**，每个 Display 是一个通道：

- **Fixed Frame** = 示波器的“参考地”。所有数据先被变换到这个坐标系，再画出来。选错参考地，所有波形都会漂。
- **Topic** = 信号输入口。插错了口（话题名/QoS 不匹配）就没有波形。
- **TF** = 坐标系换算器。它必须在**数据的时间戳**上能查到变换，否则 RViz 只能丢弃这一帧。
- **Decay Time** = 余辉。点云保留多久，太长会糊成一片并吃内存。

一个关键直觉：**RViz 不会“猜”**。数据没有 `frame_id`、TF 链断了一环、时间戳超前，RViz 的默认行为是**不显示**（并在 Status 里留一行状态），而不是显示在错误的位置。所以“看不见”时，先看 Display 的状态文字，那是最直接的证据。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $T_{F \leftarrow S}(t)$ | 从传感器坐标系 $S$ 到 Fixed Frame $F$ 的变换 | — |
| $t_m$ | 消息时间戳 | s |
| $t_{\text{now}}$ | 当前（仿真或系统）时间 | s |
| $\tau$ | Decay Time | s |
| $N_p$ | 单帧点云点数 | 个 |
| $f_d$ | 数据频率 | Hz |
| $B$ | 每秒渲染点数预算 | 点/s |
| $\delta_t$ | 可容忍的时间差 | s |

### 4.2 显示的本质是一次坐标变换

对每个几何点 $\mathbf{p}_S$（在传感器坐标系下），RViz 要把它画到 Fixed Frame：

$$
\mathbf{p}_F = T_{F\leftarrow S}(t_m)\,\mathbf{p}_S
$$

- $T$ 来自 TF 缓冲，**必须能查到 $t_m$ 时刻的值**。查不到（外推/断链）→ 该帧被丢弃。
- 这就是“为什么必须要 TF”：不是 RViz 多事，而是没有变换就无法在同一张图里对齐多路数据。
- 常见误区：以为把 Fixed Frame 改成 `base_link` 就能“绕过”TF 问题——恰恰相反，改成 `base_link` 后所有其他数据都要变换到 `base_link`，断链依旧断。

### 4.3 时间一致性判据

RViz 对时间戳的容忍是很小的。工程上把“数据年龄”定义为

$$
\delta_t = t_{\text{now}} - t_m
$$

- $\delta_t>0$：数据旧了，正常（传输与处理延迟）。量级应在数十 ms。
- $\delta_t<0$：数据来自“未来”，通常意味着**发布者用墙钟、RViz 用仿真钟**（或反之）。这是 TF 报 “extrapolation into the future” 的同源问题。
- 判据：$|\delta_t|$ 大于一个 TF 缓冲窗口（典型数百 ms 量级，具体值由发布频率决定）就会开始丢帧。

### 4.4 性能：渲染点数与帧率

每秒要画的点数近似为

$$
B \approx N_p \cdot f_d \cdot k_{\text{display}}
$$

其中 $k_{\text{display}}$ 是该 Display 的副本数（例如同时开了 `PointCloud2` 的原始与降采样两路）。

- 数值感受：$N_p=10^6$、$f_d=10$ Hz → $B=10^7$ 点/s，普通集成显卡会明显掉帧。
- 对策：① 用 `PointCloud2` 的 `Decay Time=0`；② 开体素降采样（在发布侧做，别指望 RViz）；③ 降低显示频率（部分 Display 支持 `Update Interval`）；④ 关掉不需要的可视化。
- 判据：RViz 的帧率不应成为你判断算法性能的依据。**RViz 卡不等于算法卡**，用 `top`/`nvidia-smi` 与端到端延迟指标判断真实性能。

## 5. 内部实现与数据流

### 5.1 组成与数据流

```mermaid
flowchart LR
    A[话题: scan/points/tf/marker] --> B[Display 插件实例]
    B --> C{QoS 兼容?}
    C -->|否| C1[无数据: Status=no messages]
    C -->|是| D[消息缓存/MessageFilter]
    D --> E[查 TF at stamp]
    E -->|失败| E1[Status: No transform]
    E -->|成功| F[构造渲染对象]
    F --> G[Ogre/渲染线程]
    G --> H[3D 视图/面板]
```

关键点：

1. **QoS 在订阅时确定**。用 `Reliability=Reliable` 订阅一个 `BestEffort` 的传感器话题会**收不到数据**，且不报错，只在 Status 里显示没有消息。
2. **TF 查询在渲染前**。所以“TF 断链”表现为“数据不显示”，而不是“显示在错误位置”。
3. **渲染线程与 ROS 线程分离**。RViz 卡住时 ROS 侧仍可能在正常收发，这也是“RViz 不能用来判断实时性”的原因。

### 5.2 配置文件的结构

RViz 的配置是一个 YAML（`.rviz`），顶层是 `Visualization Manager`，包含 `Global Options`（Fixed Frame、背景色、帧率）与 `Displays` 列表。**它应当随包分发并进版本控制**——这是“我的 RViz 看起来对，你的不对”的根治办法。

### 5.3 常用 Display 与关键参数

| Display | 典型话题/数据 | 关键参数 | 常见“不显示”原因 |
|---|---|---|---|
| `RobotModel` | `/robot_description` 参数 | `Description Topic`、`Alpha` | 参数未设、URDF 解析失败 |
| `TF` | `/tf`、`/tf_static` | `Marker Scale`、`Show Names` | `use_sim_time` 不一致 |
| `LaserScan` | `/scan` | `Topic`、`QoS`、`Decay Time` | QoS 不匹配、frame 无变换 |
| `PointCloud2` | `/points` | `Size`、`Color Transformer`、`Decay` | 点数过大被丢弃、字段名不匹配 |
| `Image` | `/image` | `Transport Hint`、`Normalize` | 编码不支持、压缩插件缺失 |
| `Marker`/`MarkerArray` | `/markers` | `Namespaces` 过滤 | 命名空间被过滤、生命周期已过期 |
| `Path` | `/plan` | `Line Style`、`Offset` | 只有 1 个点、frame 无变换 |
| `Map`/`OccupancyGrid` | `/map` | `Color Scheme`、`Alpha` | `QoS` 需 `Transient Local` |

## 6. 工程实现

### 6.1 一份可复用的 RViz 配置（节选）

```yaml
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: map
    Background Color: 48; 48; 48
    Frame Rate: 30
  Displays:
    - Class: rviz_default_plugins/RobotModel
      Enabled: true
      Name: RobotModel
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Durability Policy: Transient Local
        Reliability Policy: Reliable
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LaserScan
      Topic:
        Value: /scan
        Reliability Policy: Best Effort
        Durability Policy: Volatile
      Style: Flat Squares
      Size (m): 0.03
      Decay Time: 0
```

逐字段解释：

- `Fixed Frame: map`：理想参考是 `map`（全局一致）。仿真起步阶段若还没有地图，可先用 `odom`，但这会掩盖 `map→odom` 的问题。
- `Frame Rate: 30`：渲染帧率上限，与数据频率无关。
- `RobotModel` 的 `Description Topic` + `Transient Local`：`robot_description` 是 transient-local 话题，**Durability 必须匹配**，否则 RViz 后启动就收不到模型。这是“新开 RViz 模型空空”的经典原因。
- `LaserScan` 的 `Reliability: Best Effort`：传感器数据常用 Best Effort。若发布端是 Best Effort 而订阅端选 Reliable，二者不兼容 → 收不到。
- `Decay Time: 0`：只显示最新一帧。设成 5 s 会累积 5 s 的点，看起来“更厚”，但那是时间叠加的假象，做几何判断时必须为 0。
- `Style: Flat Squares` + `Size 0.03`：把点画成 3 cm 方块。点太小看不见，太大会糊。

### 6.2 启动与自定义面板

```bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix my_robot_viz)/share/my_robot_viz/rviz/model.rviz
```

- `-d` 指定配置；也可以在 launch 里 `Node(package='rviz2', executable='rviz2', arguments=['-d', cfg])`。
- 想加“一键急停”之类的按钮，需要写**自定义面板插件**：一个继承 RViz 面板基类的 C++/Python 类 + `plugin_description.xml` 声明 + `ament` 导出。要点是**插件只做 UI 与调用，不要在里面做重计算**，否则会阻塞渲染线程。插件 API 细节**以官方文档为准**。

### 6.3 真实系统落地

- **导航调试**：`map` + `Map` + `LaserScan` + `Path` + `RobotModel` 四件套，配 `TF` 看坐标系是否对齐。
- **机械臂**：`RobotModel` + `MotionPlanning`（MoveIt 插件）+ `MarkerArray`（碰撞体），见 [[07-ROS与机器人仿真/07-机器人系统集成/MoveIt2运动规划框架]]。
- **多机器人**：每个机器人一个命名空间与一套 Display，或每个机器人一个 RViz 实例。**不要把所有数据塞进一个 Fixed Frame 又不加前缀**，会互相覆盖。

## 7. 实验（无硬件可复现）

**目标**：用第 100/102 篇的模型与仿真数据，在 RViz 里同时看到模型、激光与 TF，并验证三个“不显示”的原因。**类型**：【仿真验证】。

**步骤 1**：起模型（无物理）：

```bash
ros2 launch my_robot_description display.launch.py
```

**步骤 2**：加入激光与 TF，观察 Status 文本：

```bash
ros2 run rviz2 rviz2 -d rviz/model.rviz
```

**步骤 3：故意制造三种故障并记录现象**（这是本实验的核心）

1. 把 `Fixed Frame` 改成不存在的 `world` → 预期所有 Display 报 “Fixed Frame does not exist”。
2. 把 `LaserScan` 的 Reliability 改成 `Reliable`（发布端为 Best Effort）→ 预期 Status 长期无消息。
3. 关掉 `robot_state_publisher` → 预期 `RobotModel` 报 “No transform from ...”。

**成功判据**：三种故障的现象与 8.3 节描述一致；恢复配置后模型/激光/TF 同时正常显示。**停止方式**：`Ctrl+C`；残留用 `pkill -f rviz2`。

## 8. 测试与故障排查

### 8.1 判据

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| Display 状态 | 各 Display 的 Status 文本 | `Ok` | 文本即根因线索 |
| 帧率 | RViz 渲染 fps | ≥15（主观流畅） | 低 → 点数或渲染设置问题 |
| 数据年龄 | $t_{\text{now}}-t_m$ | 数十 ms | 负值/大值 → 时钟不一致 |
| TF 完整度 | 需要显示的 frame 是否可达 | 100% | 缺环 → URDF/发布者问题 |
| 内存占用 | RViz 进程 RSS | 数百 MB 量级 | 持续增长 → Decay 累积泄漏 |

### 8.2 故障树

```mermaid
flowchart TD
    A[RViz 看不见] --> B{Status 说什么}
    B -->|Fixed Frame does not exist| B1[Fixed Frame 拼错/该 frame 未发布]
    B -->|No transform from X| B2[TF 断链/时间戳不匹配]
    B -->|no messages received| B3[话题名或 QoS 不匹配]
    B -->|Ok 但看不到| B4[尺度/颜色/遮挡/视野]
```

### 8.3 三个真实故障模式

**故障 1：新开 RViz 后 `RobotModel` 一直空，Status 为 “no messages received”。** 层次：QoS。证据：`ros2 topic info /robot_description --verbose` 看 Durability；对比 RViz 里该 Display 的 Durability 设置。验证：把 RViz 的 Durability 改为 `Transient Local`。根因：`robot_description` 是 transient-local，**后加入的订阅者在 Volatile 下只能收到“未来”的消息，而它只在启动时发一次**。

**故障 2：激光点云显示在离机器人 10 m 外，且随机器人移动而“绕着走”。** 层次：TF 或 frame_id。证据：`ros2 run tf2_ros tf2_echo base_link laser_link` 与 URDF 对比；打印 `header.frame_id`。验证：临时把 Fixed Frame 设为 `laser_link`，若点云立刻正常，说明 `laser_link` 与 `base_link` 的变换错了。根因：URDF 里安装位姿写错，或插件里 `frame_name` 与 URDF 不一致。

**故障 3：RViz 越开越卡、内存持续上涨。** 层次：Decay/点数。证据：看 `PointCloud2` 的 `Decay Time` 是否为 0；看单帧点数与频率；`top` 观察 RSS 曲线。验证：`Decay Time` 设 0，内存应稳定。根因：Decay 累积导致每秒渲染点数线性增长，同时消息缓存未释放。

## 9. 常见误区

1. **“RViz 卡说明系统实时性差”** —— 错。RViz 是独立进程的渲染器，卡只说明渲染负担重。实时性要用端到端延迟与周期抖动衡量。
2. **“Fixed Frame 随便选一个就行”** —— 错。它决定所有数据的变换目标。断链时换 Fixed Frame 只会换一种失败方式，不会修好。
3. **“QoS 用默认的就行”** —— 错。传感器用 Best Effort、`/map` 与 `robot_description` 用 Transient Local，订阅端选错就是静默无数据。
4. **“Decay Time 开着更好看”** —— 错。它是时间叠加，做几何/精度判断时会误导（点云“变厚”不代表精度高）。
5. **“RViz 配置不用进版本控制”** —— 错。配置是调试结论的载体；不保存就不可复现，团队里每个人看到的都不一样。

## 10. 自测与面试

**概念题**：RViz 的 Fixed Frame 与 TF 树根节点是什么关系？可以随便设吗？ **答案**：Fixed Frame 是“渲染参考系”，可以是 TF 树里的任意 frame，不必是根。但它必须在 TF 树里存在且与其他被显示的 frame 连通。设成与数据无关的 frame 会导致大量变换查询失败。**推荐 `map`（有地图时）或 `odom`（建图初期）**，因为它们语义稳定，见 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]。

**原理题**：为什么 `robot_description` 用 Transient Local，而 `/scan` 通常用 Best Effort？ **答案**：`robot_description` 是**低频、一次性、必须可靠送达**的配置型数据，Transient Local 让后加入的订阅者也能拿到最后一条；`/scan` 是**高频、可丢、过期即无用**的传感器数据，Best Effort 避免重传造成延迟累积。判据是 **“数据过期后还有没有价值”**：有 → 可靠+持久，没有 → 尽力而为。

**工程题**：团队里 5 个人看到的 RViz 画面都不一样，怎么治？ **答案**：① 把 `.rviz` 配置放进包内 `rviz/` 并由 launch 用 `-d` 指定；② 配置里的话题名用相对名并配合命名空间；③ 用 `use_sim_time` 统一时间基准；④ 在 README 写明“先起哪个 launch 再看 RViz”；⑤ 把关键 Display 的 QoS 显式写进配置，不依赖默认值。核心是**把可视化环境也当成可交付物**。

**排障题**：`RobotModel` 状态是 `Ok`，但模型是“一堆散件”浮在空中。查什么？ **答案**：`Ok` 只说明描述解析成功，不代表关节状态正确。依次查：① `/joint_states` 是否有数据、关节名是否与 URDF 完全一致（不一致的关节保持 0 位 → 散件）；② `robot_state_publisher` 是否收到 `joint_states`（它不产生关节状态）；③ 是否多份 `robot_state_publisher` 同时广播导致 TF 冲突（看 `/tf` 是否有重复 frame）；④ `use_sim_time` 是否一致导致 TF 时间戳错乱。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]（TF 查询与时间）、[[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]（订阅兼容性）、[[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]（消息与 frame_id）、[[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]（`-d` 与参数注入）
- 下游：[[08-感知、定位与导航/07-路径规划与导航/Nav2架构与行为树]]（用 RViz 观察导航状态）、[[07-ROS与机器人仿真/07-机器人系统集成/MoveIt2运动规划框架]]（MotionPlanning 插件）
- 协作：[[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]（RobotModel 的数据源）、[[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]（仿真数据来源）、[[04-硬件与传感器/02-激光雷达LiDAR/LiDAR测距原理与数据格式]]（点云字段与显示）
- 跨模块：[[10-机器人测试与验证/07-日志与故障排查/ROS2日志与rosbag分析]]（可视化之外的证据链）
- 测试：[[10-机器人测试与验证/06-系统集成测试/系统集成与端到端测试]]（验收时的可视化证据）

## 12. 参考资料

- ROS 2 官方教程：*Visualizing a URDF / RViz 用户指南*，https://docs.ros.org/en/rolling/Tutorials/Intermediate/URDF/URDF-Main.html （访问日期 2026-12-03；RViz 具体菜单位置随版本变化）
- RViz2 源码与插件开发文档：https://github.com/ros2/rviz （访问日期 2026-12-03；插件 API 以对应发行版分支为准）
- ROS 2 官方文档：*QoS 设置与 RViz 显示配置*，https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Quality-of-Service-Settings.html （访问日期 2026-12-03）
