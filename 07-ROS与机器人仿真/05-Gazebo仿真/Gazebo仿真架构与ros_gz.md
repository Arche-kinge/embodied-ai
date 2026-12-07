---
type: system
domain: 07-ROS与机器人仿真
level: intermediate
status: active
updated: 2026-12-03
---
# Gazebo 仿真架构与 ros_gz（Gazebo Sim and ROS 2 Bridge）

> Gazebo 是一个独立的物理仿真器，不是 ROS 的一部分。它有自己的世界、自己的传输层、自己的时钟；`ros_gz` 是这两个世界之间唯一的翻译官。

## 1. 为什么需要它

RViz 只能“画”机器人，不能“算”机器人。你要验证的东西大多与物理有关：轮子打滑后里程计漂多少、机械臂撞到桌子会不会穿模、IMU 在颠簸路面上输出什么、控制器在 100 Hz 下能不能跟上。这些问题必须有**重力、接触、摩擦、积分器**才能回答。

仿真器解决的核心问题是：**在硬件不存在或很贵的时候，用可重复、可回放、可加速的方式逼近真实物理**。

与 RViz 的分工：RViz 是**可视化与调试工具**（无物理、无时钟、无传感器模型），Gazebo 是**仿真器**（有物理、有时钟、有噪声模型）。两者常常同时开：Gazebo 算，RViz 看。

与外骨骼式“自己写一个 Python 物理循环”的区别：自己写只能处理质点/简单几何，碰撞检测、约束求解、接触摩擦、并行化都要重造。Gazebo 用成熟物理引擎（可选多个后端）把这些打包好，并把传感器、插件、资源加载统一成 SDF 描述。**一个必须先讲清的命名问题**：老一代叫 **Gazebo Classic**（`gazebo` 命令、`.world` 里 `<plugin>` 用 `libgazebo_ros_*.so`），新一代叫 **Gazebo Sim**（`gz sim` 命令、配套包名 `ros_gz_*`）。两者**不兼容**，教程混着抄是最常见的“命令找不到”来源。本笔记讲新一代（Gazebo Sim + `ros_gz`）；Classic 已停止维护，具体终止时间与版本对应关系**以官方文档为准**。

## 2. 前置知识与边界

**前置（依赖）**：模型与 link/joint 语义见 [[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]；参数化见 [[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]；launch 编排见 [[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]；话题/QoS 见 [[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]；仿真时间与 TF 见 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]。

**范围**：Gazebo Sim 的分层架构、世界/模型/插件三类描述、`ros_gz_bridge` 的话题映射与方向、时钟与 `use_sim_time`、物理引擎与实时因子、启动流程、性能取舍。

**不适用**：具体传感器噪声参数见 [[07-ROS与机器人仿真/05-Gazebo仿真/传感器仿真与噪声模型]]；控制器接线见 [[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]；Gazebo 之外的仿真器（Isaac Sim、MuJoCo 等）只做概念对比。

**版本说明**：Gazebo Sim 的版本按字母序列发布，`ros_gz` 与 ROS 发行版有配对关系；**命令名（`gz sim` / `ign gazebo`）、插件库名、bridge 配置格式在不同版本间有变化，一律以官方文档为准**，不要在笔记里背版本号。

## 3. 直观理解

把 Gazebo 想成**一个剧场**：

- **世界（world）** = 舞台 + 灯光 + 重力规则。它自己走时间，不看你电脑快慢。
- **模型（model）** = 演员。由 link（身体部位）和 joint（关节）组成，带质量与碰撞体。
- **插件（plugin）** = 剧本与提词器。它让演员“会动”：轮子按指令转、相机拍照、IMU 报数。插件是编译好的共享库，不是配置项。
- **物理引擎** = 舞台机械。它按固定步长推进所有刚体的状态。
- **`ros_gz_bridge`** = 翻译。剧场内部说 Gazebo Transport 的话，ROS 2 说 DDS 的话，中间必须有人逐条翻译话题名与消息类型。

关键直觉：**Gazebo 不读 ROS 的话题，ROS 不读 Gazebo 的话题**。你在 Gazebo 里给轮子加 `cmd_vel` 插件，它监听的是 Gazebo 侧的 `cmd_vel`；ROS 侧发的 `/cmd_vel` 要经 bridge 才能过去。忘了这一步，现象是“发了指令但车不动”，而两边日志都正常——这是本模块最高频的坑。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $\Delta t_{\text{sim}}$ | 物理步长（step size） | s |
| $f_{\text{sim}}$ | 物理更新频率 $=1/\Delta t_{\text{sim}}$ | Hz |
| $t_{\text{sim}}$ | 仿真世界时间 | s |
| $t_{\text{wall}}$ | 墙钟时间 | s |
| $\text{RTF}$ | 实时因子（Real Time Factor） | 无量纲 |
| $n_{\text{step}}$ | 已推进的步数 | 步 |
| $m$ | 刚体质量 | kg |
| $\mathbf{q},\dot{\mathbf{q}}$ | 广义坐标与广义速度 | — |

### 4.2 时间推进与实时因子

物理引擎按固定步长离散积分。最简单的半隐式欧拉（semi-implicit Euler）形式：

$$
\dot{\mathbf{q}}_{k+1}=\dot{\mathbf{q}}_{k}+\Delta t_{\text{sim}}\,\mathbf{M}^{-1}\left(\boldsymbol{\tau}_k-\mathbf{C}(\mathbf{q}_k,\dot{\mathbf{q}}_k)\right),\qquad
\mathbf{q}_{k+1}=\mathbf{q}_k+\Delta t_{\text{sim}}\,\dot{\mathbf{q}}_{k+1}
$$

- $\mathbf{M}$ 是质量矩阵（由各 link 的 `mass` 与 `inertia` 组装），$\mathbf{C}$ 包含重力、科氏力与接触力。
- **先更新速度、再用新速度更新位置**，这就是“半隐式”与显式欧拉的区别；它在大步长下更稳定，是多数物理引擎的默认选择（具体积分器**以引擎文档为准**）。
- 步长 $\Delta t_{\text{sim}}$ 越小，接触求解越准、越不容易“穿透”，但每帧计算量上升。

实时因子定义为

$$
\text{RTF}=\frac{t_{\text{sim}}}{t_{\text{wall}}}=\frac{n_{\text{step}}\cdot\Delta t_{\text{sim}}}{t_{\text{wall}}}
$$

- $\text{RTF}=1$ 表示仿真与真实等速；$<1$ 表示**跑不动**（仿真比真实慢）；$>1$ 表示快于真实（加速仿真，通常在无渲染、无传感器的场景下）。数值感受：$f_{\text{sim}}=1000$ Hz 时每步只有 1 ms 预算；一台普通笔记本跑带 4 轮接触 + 激光雷达的场景，RTF 常在 0.5–0.9 之间。这是**工程经验量级，不是规格**。诊断意义：RTF 掉到 0.3 时，你的控制器看到的“100 Hz”实际只有 30 Hz，PID 会表现异常——**先解决 RTF，再调参数**。

### 4.3 为什么步长与频率必须成对设计

传感器插件按“每 $N$ 步更新一次”实现，因此传感器实际频率为

$$
f_{\text{sensor}}=\frac{f_{\text{sim}}}{N}
$$

想让 IMU 输出 100 Hz，可以 $f_{\text{sim}}=1000, N=10$；也可以 $f_{\text{sim}}=200, N=2$。前者接触更准但更慢，后者更快但可能穿透。**这是仿真里最典型的“精度 vs 速度”旋钮**，没有唯一正确答案，要看任务：导航仿真更关心传感器频率，抓取仿真更关心接触精度。

## 5. 内部实现与数据流

### 5.1 包结构树

```
src/my_robot_gazebo/
├── package.xml / CMakeLists.txt
├── worlds/
│   ├── empty.sdf                  # 空世界：只有地面与太阳
│   └── warehouse.sdf              # 带货架的仓库世界
├── models/shelf/                  # 自定义静态模型：model.sdf + model.config
├── config/
│   ├── bridge.yaml                # ros_gz_bridge 话题映射（逐条）
│   └── gazebo_params.yaml         # 插件参数（噪声、更新率）
└── launch/
    ├── gazebo.launch.py           # 起 gz sim + 生成实体
    └── sim_with_robot.launch.py   # 再叠加 rsp / bridge / rviz
```

### 5.2 架构与数据流

```mermaid
flowchart TB
    subgraph GZ[Gazebo Sim 进程]
        W[世界 SDF] --> PHY[物理引擎 步长/求解器]
        W --> SYS[系统插件 传感器/控制器/场景广播]
        PHY --> SYS
    end
    subgraph BR[ros_gz_bridge]
        T1[gz→ros]
        T2[ros→gz]
    end
    subgraph ROS[ROS 2 图]
        CTRL[控制器/导航栈]
        RV[RViz2]
    end
    SYS -->|scan/imu/odom| T1
    T1 --> CTRL
    CTRL -->|cmd_vel| T2
    T2 -->|cmd_vel| SYS
    SYS -->|/clock| ROS
    ROS -->|/tf| RV
```

要点：**`/clock` 是单向的 gz→ros**，且必须被所有人遵守。ROS 节点只有在 `use_sim_time=true` 时才会用 `/clock` 而不是系统时钟；漏了这个参数，现象是 TF 报 “extrapolation into the future”、bag 时间戳错乱、定时器按墙钟跑。

### 5.3 关键概念与参数

| 项 | 含义 | 典型量级 | 调大/调小的影响 |
|---|---|---|---|
| 物理步长 | 一次积分的 $\Delta t_{\text{sim}}$ | 1 ms（接触场景常更小） | 大 → 快但穿透/抖；小 → 准但 RTF 降 |
| 求解器迭代次数 | 接触约束迭代 | 数十次量级 | 大 → 接触更硬更稳；小 → 软、易下沉 |
| 实时因子 RTF | 仿真/墙钟 | 目标 ≥0.8 | <0.5 时控制器行为不可信 |
| 渲染开关 | GUI/相机渲染 | 无头可关 | 关掉可显著提升 RTF |
| bridge 方向 | `GZ_TO_ROS`/`ROS_TO_GZ`/`BIDIRECTIONAL` | 按话题语义选 | 双向会导致指令回声/抖动 |
| `use_sim_time` | 是否用 `/clock` | 仿真中应为 true | false → 时间基准分裂 |

## 6. 工程实现

### 6.1 世界文件（`worlds/empty.sdf`，节选）

```xml
<?xml version="1.0"?>
<sdf version="1.9">
  <world name="default">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>   <!-- Δt_sim = 1 ms -->
      <real_time_factor>1.0</real_time_factor> <!-- 目标 RTF，非硬上限 -->
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>

    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
  </world>
</sdf>
```

逐字段解释：

- `<max_step_size>`：物理步长。写 0.001 表示 1 kHz。**这是 RTF 与精度最主要的旋钮**，先动它。
- `<real_time_factor>`：**目标值不是限速器**。仿真器会尽力跑，跑不到就低于 1；写成 2 也不会自动变快。
- `gz-sim-physics-system`：物理系统插件，没有它世界是“静止的”。
- `gz-sim-user-commands-system`：处理“生成/删除实体”的请求，`spawn` 靠它。
- `gz-sim-scene-broadcaster-system`：把位姿与场景图广播出去，RViz/GUI 与 `ros_gz` 的 `/tf` 桥接依赖它。
- `<include><uri>model://...`：从资源路径加载模型。找不到模型是新手最常见的启动失败，见 8.3。

### 6.2 桥接配置（`config/bridge.yaml`，节选）

```yaml
- ros_topic_name: "scan"
  gz_topic_name: "scan"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
- ros_topic_name: "clock"
  gz_topic_name: "clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS
```

逐字段解释：

- `ros_type_name` / `gz_type_name`：**两边消息类型必须真实存在且能被转换**。类型写错的现象是 bridge 启动即报 “no bridge type” 或话题建了但没数据。
- `direction`：**传感器的方向是 GZ_TO_ROS，指令的方向是 ROS_TO_GZ**。这是最容易写反的一对；写成 `BIDIRECTIONAL` 时，Gazebo 的回声可能让控制器振荡。
- `ros_topic_name`：可以带命名空间（如 `robot1/cmd_vel`），多机器人时**必须**按命名空间隔离，否则两台车收到同一份指令。
- `gz_topic_name`：对应 Gazebo Transport 的话题名，不一定与 ROS 侧同名，映射关系写在这里就是文档。

### 6.3 启动（`launch/sim_with_robot.launch.py` 关键片段）

```python
gz_sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(
    os.path.join(pkg_gazebo_ros, 'launch', 'gz_sim.launch.py')),
    launch_arguments={'gz_args': f'-r {world} '}.items())
bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
              parameters=[{'config_file': bridge_yaml, 'use_sim_time': True}])
```

- `-r` 表示启动后立刻开始运行（run）；不加就停在暂停状态，现象是“世界在但时间不走”。
- `use_sim_time: True` 必须给 bridge 与所有下游节点；`robot_state_publisher` 也常需显式设置，**以发行版行为为准**。
- 真实项目里通常还会加一个 `spawn_entity.py`（或等价节点）用 `/robot_description` 把机器人放进去，并在 spawn 完成后再启动控制器。

## 7. 实验（无硬件可复现）

**目标**：在空世界里生成差速小车，用 ROS 话题遥控并验证时钟。**类型**：【仿真验证】。

**步骤 1：起世界**

```bash
gz sim -r src/my_robot_gazebo/worlds/empty.sdf
```

预期：GUI 打开，地面 + 太阳，左下角显示仿真时间在走。

**步骤 2：生成机器人并桥接**

**步骤 2：生成机器人并桥接**：`ros2 launch my_robot_gazebo sim_with_robot.launch.py`（Windows 侧在 WSL2 内执行同一条命令，前面加 `wsl`）。

**步骤 3：验证三件事**

```bash
ros2 topic hz /clock                 # 预期稳定在数十 Hz 量级（取决于世界配置）
ros2 topic echo /clock --once        # 确认 rosgraph_msgs/msg/Clock
ros2 param get /robot_state_publisher use_sim_time
```

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.5}}"
```

预期现象：Gazebo 窗口里小车画圆弧；`ros2 topic echo /odom` 有数据；RViz 里 TF 跟着动。

**成功判据**：① `/clock` 有数据且单调递增；② `/cmd_vel` 发布后 Gazebo 实体内位姿变化；③ `ros2 run tf2_ros tf2_echo odom base_link` 无 extrapolation 报错；④ GUI 里显示 RTF 在 0.8 以上（无头模式用日志读）。**停止方式**：`Ctrl+C`；残留进程用 `pkill -f "gz sim"`。

## 8. 测试与故障排查

### 8.1 判据

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| RTF | $t_{\text{sim}}/t_{\text{wall}}$ | ≥0.8 | <0.5：控制器/导航结果不可信 |
| 时钟频率 | `/clock` 的 hz | 与配置的发布率一致 | 0：世界未运行或 bridge 未起 |
| 指令端到端延迟 | 发指令到位姿变化的时延 | 数十 ms 量级 | 过大：bridge 队列/步长过大 |
| 传感器频率 | 每类传感器 hz | 与 $f_{\text{sim}}/N$ 相符 | 偏低：$N$ 或 RTF 问题 |
| 穿透率 | 观察穿模的帧数占比 | 0 | >0：步长过大或碰撞体太薄 |

### 8.2 故障树

```mermaid
flowchart TD
    A[仿真异常] --> B{时间在走吗}
    B -->|不走| B1[未加 -r / 世界暂停]
    B -->|走| C{ROS 侧有 /clock 吗}
    C -->|没有| C1[bridge 缺 clock 条目或方向写反]
    C -->|有| D{指令生效吗}
    D -->|不生效| D1[cmd_vel 方向错/话题名不匹配]
    D -->|生效但行为怪| D2[RTF 低 / 惯量碰撞参数错]
```

### 8.3 三个真实故障模式

**故障 1：`Unable to find model` 或世界加载后只有地面。** 层次：资源路径。证据：终端日志里 `model://shelf` 解析失败的完整路径；检查 `GZ_SIM_RESOURCE_PATH`（变量名随版本变化，**以官方文档为准**）是否包含 `models/` 的父目录。验证：把模型放到默认资源路径或用绝对 `file://` URI 试一次。根因：路径未导出 > 模型目录缺 `model.config` > 大小写不匹配（Linux 区分大小写）。

**故障 2：`ros2 topic echo /cmd_vel` 有数据，但 Gazebo 里车不动。** 层次：桥接或插件。证据：`gz topic -l` 看 Gazebo 侧是否存在 `cmd_vel`；`gz topic -e -t /cmd_vel` 看有无消息；对照 bridge.yaml 的 `direction`。验证：临时把 direction 改成 `BIDIRECTIONAL` 观察是否生效（**只用于定位，不要留在配置里**）。根因排序：direction 写反 > 话题名不匹配（含前导 `/` 差异）> 模型没挂差速驱动插件。

**故障 3：TF 报 `Lookup would require extrapolation into the future`。** 层次：时间基准。证据：`ros2 param get <node> use_sim_time` 是否为 false；`/clock` 是否比 TF 时间戳慢。验证：给所有节点统一设 `use_sim_time:=true` 并重启。根因：**混用墙钟与仿真钟**——只要有一个节点没切，整条 TF 链就会周期性报错。

## 9. 常见误区

1. **“Gazebo 是 ROS 的一个包”** —— 错。Gazebo 可独立运行（`gz sim`），不依赖 ROS；`ros_gz` 才是桥。这也意味着 Gazebo 的报错要去 Gazebo 的日志里找。
2. **“`real_time_factor` 设成 5 就能 5 倍速”** —— 错，它是目标值。真加速要靠减少渲染、提高步长、简化碰撞体。
3. **“仿真慢就调小步长”** —— 反了。步长越小越慢。要先确认慢的原因是物理、渲染还是 bridge。
4. **“Classic 的插件能直接用在 Gazebo Sim”** —— 错。`libgazebo_ros_*` 与 `gz-sim-*-system` 是两套 API，插件名、参数标签都不同。
5. **“传感器频率在插件里设了就一定准”** —— 错。实际频率受 $f_{\text{sim}}/N$ 与 RTF 双重制约；RTF<1 时“仿真 100 Hz”在墙钟上只有几十 Hz。

## 10. 自测与面试

**概念题**：`/clock` 为什么必须存在？如果所有节点都不设 `use_sim_time` 会怎样？ **答案**：`/clock` 把仿真时间发布给 ROS 图，使 TF、定时器、bag、消息头时间戳都基于同一时间轴。若都不设 `use_sim_time`，系统用墙钟：仿真加速时消息时间戳与物理事件错位（10 s 仿真在 2 s 墙钟内跑完），TF 外推、bag 回放、时间同步全部失真。推理要点：**时间是一个全局契约，不是每个节点自己的事**。

**原理题**：RTF 从 0.9 掉到 0.4，你的 100 Hz 控制器会发生什么？ **答案**：仿真里控制器仍按“仿真时间 100 Hz”触发，但每帧墙钟耗时变长，等价于真实系统的控制周期被拉长到 2.5 倍。若控制器参数是在 RTF≈1 下调的，低 RTF 下等效增益与相位裕度变化，可能振荡或超调。工程上必须**在 RTF 达标的条件下调参**，并记录 RTF 作为实验元数据。

**工程题**：要同时跑 3 台机器人，如何组织话题与 TF？ **答案**：① Gazebo 侧每个模型用不同 `name`，插件参数里给不同 `topic_name`；② bridge 用命名空间 `robot1/`、`robot2/`；③ TF 用 `robot1/odom`→`robot1/base_link` 前缀，或每台机器人一个 `frame_prefix`；④ 各自一份 `robot_state_publisher` 与命名空间。核心是**从世界到话题到坐标系三层都隔离**，任何一层漏了都会互相串。

**排障题**：世界能起、`/clock` 正常、`/scan` 有数据，但 RViz 里激光点云位置完全错。查什么？ **答案**：① `odom`→`base_link`→`laser_link` 的 TF 是否完整（`view_frames`）；② `laser_link` 的安装位姿在 URDF 与 Gazebo 模型里是否一致（**两处各写一份是最常见的不一致源**）；③ 激光插件的 `frame_name` 参数是否等于 URDF 的 link 名；④ 时间戳是否来自仿真时间（`header.stamp` 与 `/clock` 比较）。推理链：**数据有 → 坐标系对不对 → 时间对不对**。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]（被仿真的对象）、[[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]（生成模型）、[[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]（启动编排）、[[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]（`/clock` 与 TF 时间）
- 下游：[[07-ROS与机器人仿真/05-Gazebo仿真/传感器仿真与噪声模型]]（把传感器配出物理意义）、[[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]（用 `gz_ros2_control` 插件接管关节）、[[07-ROS与机器人仿真/06-Rviz2可视化/RViz2可视化与插件]]（看仿真结果）
- 协作：[[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]（传感器数据的 QoS 选择）、[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]（记录仿真实验）
- 跨模块：[[10-机器人测试与验证/06-系统集成测试/仿真测试与Sim2Real验证]]（仿真可信度）、[[12-综合项目与工程案例/02-仿真项目/00-综合项目路线]]（把仿真串成项目）
- 测试：[[10-机器人测试与验证/03-性能测试/精度延迟与吞吐测试]]（RTF 与延迟测量方法）

## 12. 参考资料

- Gazebo 官方文档：*Gazebo Sim 用户指南（world / model / plugin / physics）*，https://gazebosim.org/docs （访问日期 2026-12-03；各版本命令与插件名以该文档对应版本为准）
- ROS 官方文档：*ros_gz（Gazebo + ROS 2 集成）*，https://docs.ros.org/en/rolling/p/ros_gz/ （访问日期 2026-12-03）
- `ros_gz_bridge` 配置说明：https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge （访问日期 2026-12-03；YAML 字段名跨版本有调整，待核实具体版本）
- Gazebo 官方教程：*SDFormat 规范*，http://sdformat.org/spec （访问日期 2026-12-03）
