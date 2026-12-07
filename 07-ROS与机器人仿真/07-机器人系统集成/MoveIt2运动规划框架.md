---
type: system
domain: 07-ROS与机器人仿真
level: advanced
status: active
updated: 2026-12-03
---
# MoveIt2 运动规划框架（MoveIt 2 Motion Planning Framework）

> MoveIt2 把“我想让末端到那个位姿”翻译成一串带时间戳的关节轨迹，并负责避障、检查可达性、交给控制器执行。它是机械臂软件的“操作系统层”。

## 1. 为什么需要它

手写机械臂抓取的最小版本是：调用逆解算 6 个关节角 → 线性插值 → 发给控制器。它会在四个地方崩掉：① 逆解无解或多解选错（撞到限位）；② 中间过程撞到桌子（插值不避障）；③ 关节速度超限（没做时间参数化）；④ 到点后误差累积（没有闭环执行与反馈）。

MoveIt2 解决的核心问题是：**在构型空间里做带约束的搜索，并把结果变成可执行、可监控的轨迹**。它同时提供场景管理（碰撞世界）、正逆解、规划器插件、轨迹后处理、执行监控。

它与相邻组件的关系必须分清：

- **与 `ros2_control`**：MoveIt2 **不直接驱动电机**。它把轨迹发给 `joint_trajectory_controller`（一个 ros2_control 控制器），由后者按周期写命令。规划与执行是两层，见 [[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]。
- **与 Nav2**：Nav2 规划移动底盘（2D/SE2），MoveIt2 规划机械臂（高维构型空间）。移动操作需要两者协同，见 [[11-机器人应用与产品/04-移动操作机器人/移动操作机器人系统]]。
- **与 RViz**：MoveIt2 提供 `MotionPlanning` 显示与交互插件，规划的可视化在 RViz 里完成，见 [[07-ROS与机器人仿真/06-Rviz2可视化/RViz2可视化与插件]]。

## 2. 前置知识与边界

**前置（依赖）**：模型与关节限位见 [[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]；参数化见 [[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]；控制器与执行端见 [[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]；位姿与齐次变换见 [[02-数学基础/02-线性代数/旋转与齐次变换]]；逆运动学数值解见 [[01-机器人基础理论/04-机器人运动学/三维机械臂逆运动学数值解法]]；采样规划原理见 [[06-机器人控制与算法/07-运动规划算法/RRT与RRT星]]；轨迹插值与时间参数化见 [[06-机器人控制与算法/03-轨迹规划/轨迹插值与速度规划]]。

**范围**：`move_group` 架构、SRDF 与规划组、规划场景与碰撞、规划器插件、执行链路、与 ros2_control 的衔接。

**不适用**：具体规划算法的推导（见 [[06-机器人控制与算法/07-运动规划算法/A星与Dijkstra]] 与 [[06-机器人控制与算法/07-运动规划算法/RRT与RRT星]]）；抓取位姿生成（见 [[09-AI与具身智能/07-具身智能应用/视觉抓取系统]]）；力控与柔顺（见 [[06-机器人控制与算法/05-机械臂控制/机械臂阻抗与导纳控制]]）。

**版本说明**：MoveIt2 的 launch 文件、`moveit_config` 的生成方式、以及参数文件切分（`ompl_planning.yaml` 等）在不同发行版间有调整；**具体参数名与文件布局一律以官方文档与自动生成的配置包为准**，本笔记只讲结构与判据。

## 3. 直观理解

把 MoveIt2 想成**一台带导航的扫地机器人**，只不过它打扫的是“关节角空间”：

- **构型空间（configuration space）**：6 轴臂就是 6 维空间，每个点是一组关节角。末端位姿只是这个空间的一个“投影”。
- **规划** = 在这个 6 维空间里，从当前点找一条到目标点、且不穿过“障碍区”的路径。障碍区是“机械臂撞到东西”的所有关节角集合。
- **碰撞检测** = 判断某个关节点是否落在障碍区。它调用几何库对 link 的碰撞体做相交测试。
- **时间参数化** = 给这条几何路径配速度曲线，使每关节不超过 `max_velocity`/`max_acceleration`。

关键直觉：**“末端走直线”在关节空间里不是直线**。笛卡尔直线约束会让规划变难（可能无解），而关节空间规划更容易但末端轨迹是弯的。MoveIt2 让你选，但没有“又直又快又一定成功”的选项——这是物理约束，不是软件缺陷。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $\mathbf{q}$ | 关节构型向量，$\mathbf{q}\in\mathbb{R}^n$ | rad 或 m |
| $n$ | 规划组自由度 | 个 |
| $\mathcal{C}$ | 构型空间 | — |
| $\mathcal{C}_{\text{obs}}$ | 碰撞构型集合（障碍区） | — |
| $\mathcal{C}_{\text{free}}$ | 自由构型集合 $=\mathcal{C}\setminus\mathcal{C}_{\text{obs}}$ | — |
| $T_{\text{base}}^{\text{tool}}(\mathbf{q})$ | 正运动学，$\in SE(3)$ | — |
| $s(t)$ | 路径参数（0→1） | 无量纲 |
| $\dot s,\ddot s$ | 路径速度与加速度 | 1/s, 1/s² |
| $\mathbf{J}(\mathbf{q})$ | 雅可比，$\in\mathbb{R}^{6\times n}$ | — |
| $d_{\min}$ | 最小碰撞距离 | m |

### 4.2 规划问题的形式化

规划要解的是：

$$
\text{find } \mathbf{q}(s):[0,1]\to\mathcal{C}_{\text{free}},\quad
\mathbf{q}(0)=\mathbf{q}_{\text{start}},\ \mathbf{q}(1)=\mathbf{q}_{\text{goal}},\quad
\text{s.t. } \mathbf{q}(s)\notin\mathcal{C}_{\text{obs}}\ \forall s
$$

- 约束来自：关节限位（$\mathbf{q}_{\min}\le\mathbf{q}\le\mathbf{q}_{\max}$）、碰撞（$d_{\min}>0$）、可能的笛卡尔约束（末端沿直线/保持姿态）。
- **采样型规划器**（如 RRT 系列及其 OMPL 实现）在 $\mathcal{C}_{\text{free}}$ 里随机采样并连接，概率完备但非最优；**优化型规划器**（如 STOMP/CHOMP 类）从初始猜测迭代降代价；**工业型规划器**（如 Pilz 的 PTP/LIN/CIRC）走解析几何路径，可预测性强但避障能力弱。**具体可用插件以你的发行版为准**。
- 工程判据：$n$ 越大、$\mathcal{C}_{\text{obs}}$ 越复杂，采样规划的成功率越低、耗时越长。$n=6$ 时通常秒级；$n=7$ 加冗余会明显变慢。

### 4.3 碰撞检测与距离

碰撞检测的核心是“最小距离”查询：

$$
d_{\min}=\min_{i,j}\ \operatorname{dist}\big(\mathcal{G}_i(\mathbf{q}),\mathcal{G}_j(\mathbf{q})\big)
$$

其中 $\mathcal{G}_i$ 是第 $i$ 个碰撞体（通常是凸包/包围体层级）。判据是 $d_{\min}>0$（严格来说是 $>\varepsilon$ 的**安全裕度**，`collision padding`）。

- 用**凸包**近似凹形物体：检测快，但会“虚胖”，导致规划在窄通道失败。这是“明明有空间却规划不出来”的常见原因。
- `padding` 加大会更安全但更保守；减小能通过窄缝但风险上升。典型量级是毫米到厘米，**按任务与定位误差确定，不要照抄**。
- 自身碰撞（self-collision）默认开启：相邻 link 通常被 SRDF 的 `disable_collisions` 豁免，否则永远“自撞”。

### 4.4 时间参数化与执行可行性

几何路径 $\mathbf{q}(s)$ 变成轨迹需要 $s(t)$，满足

$$
\left|\dot q_i\right|=\left|\frac{\partial q_i}{\partial s}\dot s\right|\le \dot q_i^{\max},\qquad
\left|\ddot q_i\right|\le \ddot q_i^{\max}
$$

- 这就是“时间最优/时间缩放”问题：给定路径，求满足逐关节速度加速度约束的最快 $s(t)$（见 [[06-机器人控制与算法/03-轨迹规划/时间最优轨迹规划]]）。
- 工程含义：**规划成功 ≠ 可执行**。若 URDF 的 `velocity` 限位写得比真实电机大，规划器会给出“看起来合法但执行时超速”的轨迹。
- 执行端还会做插值：控制器按自己的周期对轨迹重采样。若轨迹点间隔远大于控制周期，插值误差可能触发限位保护。

## 5. 内部实现与数据流

### 5.1 架构

```mermaid
flowchart TB
    UI[RViz MotionPlanning 插件 / MoveGroup Action 客户端] --> MG[move_group 节点]
    subgraph MG_IN[规划管线]
        MG --> PS[Planning Scene Monitor]
        MG --> PG[规划组与运动学求解器]
        MG --> PL[规划器插件: 采样/优化/工业]
        MG --> TP[轨迹后处理与时间参数化]
    end
    PS -->|监听 /monitored_planning_scene| SCENE[规划场景<br/>机器人 + 碰撞世界]
    PG -->|/compute_ik 服务| IK[IK 求解器]
    PL --> TP
    TP -->|Action: FollowJointTrajectory| JTC[joint_trajectory_controller]
    JTC -->|command interfaces| HW[ros2_control 硬件/仿真]
    HW -->|/joint_states| MG
    MG -->|/display_planned_path| UI
```

分工要点：

- **`move_group` 是唯一的大脑**。它持有规划场景、调用运动学、选择规划器、后处理、发送 Action。
- **规划场景由两部分组成**：机器人自身（来自 URDF/SRDF）与碰撞世界（来自传感器点云或手工添加的碰撞体）。世界更新不及时 → 规划撞已存在的物体。
- **执行走 Action，不走话题**。因为需要反馈、需要取消、需要结果确认，见 [[07-ROS与机器人仿真/01-ROS2基础/服务与动作通信]]。

### 5.2 规划到执行的数据流

```mermaid
sequenceDiagram
    participant C as 客户端(RViz/脚本)
    participant M as move_group
    participant P as 规划器插件
    participant T as joint_trajectory_controller
    participant H as 硬件
    C->>M: MoveGroup Action: goal(位姿/关节目标)
    M->>M: 检查起始状态与场景
    M->>P: plan(start, goal, constraints)
    P-->>M: 关节路径 + 规划耗时
    M->>M: 时间参数化 + 可行性校验
    M-->>C: 返回轨迹(可先预览)
    C->>M: execute()
    M->>T: FollowJointTrajectory Action
    T->>H: 周期写命令接口
    H-->>T: 状态反馈
    T-->>M: feedback/result
    M-->>C: 执行完成
```

注意 `plan` 与 `execute` 是**两个阶段**：先规划再执行，中间可以预览与取消。生产系统里常见做法是“规划成功 → 人工确认 → 执行”，避免误动作。

### 5.3 关键概念与参数

| 项 | 含义 | 典型量级 | 影响 |
|---|---|---|---|
| `planning_group` | 规划组（一组 joint） | 按机械结构 | 组划分错 → 规划维度错 |
| 规划器 `planner_id` | 插件与算法名 | 按发行版可用列表 | 选错 → 找不到插件报错 |
| `planning_time` | 单次规划时间上限 | 1–5 s 量级 | 大 → 成功率高但响应慢 |
| `num_planning_attempts` | 尝试次数 | 数次到数十次 | 大 → 成功率上升、耗时代价 |
| `max_velocity_scaling` | 速度缩放因子 | 0.1–1.0 | 小 → 安全但慢 |
| `collision padding` | 碰撞安全裕度 | 毫米到厘米 | 大 → 保守、易失败 |
| 目标容差 | 位姿/关节允许误差 | 按精度要求 | 过严 → 永远“规划失败” |

## 6. 工程实现

### 6.1 SRDF：语义配置（`config/my_robot.srdf`，节选）

```xml
<robot name="my_robot">
  <group name="arm">
    <chain base_link="base_link" tip_link="tool0"/>
  </group>

  <group name="gripper">
    <joint name="finger_left_joint"/>
    <joint name="finger_right_joint"/>
  </group>

  <group_state name="home" group="arm">
    <joint name="shoulder_joint" value="0"/>
    <joint name="elbow_joint" value="0.8"/>
  </group_state>

  <disable_collisions link1="base_link" link2="shoulder_link" reason="Adjacent"/>
  <disable_collisions link1="shoulder_link" link2="upper_arm_link" reason="Never"/>
</robot>
```

逐字段解释：

- `<group name="arm">` + `<chain base_link tip_link>`：**规划组的定义**。链式结构用 `chain`，树状/任意子集用 `<joint>` 列表。名字必须与 URDF 逐字一致，否则报 “no kinematic chain”。
- `group_state`：常用预设位姿（如 `home`），可直接作为规划目标。**这比每次手填关节角可靠得多**。
- `disable_collisions`：豁免碰撞检查的 link 对。`reason="Adjacent"` 表示相邻连杆（共享关节，物理上必然接触）；`reason="Never"` 表示几何上永不接触（如底座与末端在某些构型下）。**漏配会“永远自撞”，多配会漏检真实碰撞**——这是 SRDF 最需要人工审查的部分。
- 为什么 SRDF 单独存在：URDF 只描述几何与运动学，**“哪些 link 属于一个规划组”“哪些 link 对不算碰撞”是应用语义**，不能混进模型文件（否则仿真器与可视化都会被影响）。

### 6.2 moveit_config 包结构

```
src/my_robot_moveit_config/
├── config/
│   ├── my_robot.srdf              # 规划组、预设位姿、碰撞豁免
│   ├── kinematics.yaml            # IK 求解器与超时
│   ├── joint_limits.yaml          # 覆盖 URDF 的速度/加速度限位
│   ├── ompl_planning.yaml         # 各规划器参数
│   └── moveit_controllers.yaml    # 轨迹执行器映射
├── launch/
│   ├── move_group.launch.py       # 只起 move_group
│   └── demo.launch.py             # move_group + rsp + rviz + 假控制器
└── rviz/
    └── moveit.rviz                # MotionPlanning 面板配置
```

`joint_limits.yaml` 值得单独强调：**它常被用来覆盖 URDF 的限位**。若两处不一致，规划用一套、控制器校验用另一套，会出现“规划成功、执行拒绝”的怪现象。

### 6.3 执行端衔接（`moveit_controllers.yaml` 要点）

```yaml
moveit_simple_controller_manager:
  controller_names:
    - arm_controller
  arm_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory
    joints: [shoulder_joint, elbow_joint, wrist_joint]
```

- `type: FollowJointTrajectory`：对应 `joint_trajectory_controller` 提供的 Action。
- `action_ns`：相对命名空间，最终 Action 名要能被 `move_group` 解析；命名空间不一致是“执行没反应”的头号原因。
- 若 `controller_names` 为空，MoveIt 会用 “fake execution”（只更新 RViz 不驱动硬件）。**看到机械臂在 RViz 里动但仿真/真机不动，先查这里**。

## 7. 实验（无硬件可复现）

**目标**：在仿真里规划一条避障轨迹并执行，验证 SRDF、规划与执行三环。**类型**：【仿真验证】。

**步骤 1**：起 MoveIt 演示（假执行）观察规划：

```bash
ros2 launch my_robot_moveit_config demo.launch.py
```

在 RViz 的 `MotionPlanning` 面板里拖动目标、点 `Plan`。预期：出现彩色轨迹，`Plan` 返回耗时，状态显示 `SUCCESS`。

**步骤 2**：加一个障碍物再规划。预期：轨迹绕开障碍；把障碍放到“必须穿过”的位置，预期 `Plan` 返回 `FAILURE` 且提示 `Unable to find a valid plan`。

**步骤 3**：接真实执行端（仿真控制器）：

```bash
ros2 launch my_robot_bringup sim_control.launch.py     # 带 joint_trajectory_controller
ros2 launch my_robot_moveit_config move_group.launch.py
```

再点 `Execute`。预期：Gazebo 里机械臂按轨迹运动，`/joint_states` 跟随。

**成功判据**：① 无障碍时规划成功率 100%（重复 10 次）；② 障碍挡死时明确返回失败而不是给出穿模轨迹；③ `Execute` 后末端到达误差在容差内；④ `ros2 control list_controllers` 中轨迹控制器为 `active`。**停止方式**：`Ctrl+C`。

## 8. 测试与故障排查

### 8.1 判据

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| 规划成功率 | 成功次数/尝试次数 | 常见场景 >95% | 低：场景过难或容差过严 |
| 规划耗时 | 单次 `plan()` 墙钟 | 与 `planning_time` 同量级 | 触顶=总在超时边界 |
| 末端到位误差 | 目标位姿与实测差 | 在容差内 | 大：标定/控制器跟踪问题 |
| 轨迹可行性 | 速度/加速度是否越限 | 100% 合规 | 越限：限位配置不一致 |
| 碰撞体一致性 | 场景中物体数 | 与真实场景一致 | 缺失：点云未更新场景 |

### 8.2 故障树

```mermaid
flowchart TD
    A[规划/执行异常] --> B{哪一步}
    B -->|plan 失败| B1{起始状态合法吗}
    B1 -->|否| B2[起始状态与 /joint_states 不符]
    B1 -->|是| B3[目标不可达/碰撞/容差过严]
    B -->|plan 成功但不执行| C1[controller_names 为空/fake execution]
    B -->|执行但不动| C2[Action 名不匹配 / 控制器未 active]
    B -->|执行后误差大| C3[标定/跟踪增益/限位]
```

### 8.3 三个真实故障模式

**故障 1：`No kinematic chain found between base_link and tool0`。** 层次：SRDF 与 URDF 一致性。证据：`check_urdf` 的树里 `tool0` 是否存在；SRDF 的 `base_link`/`tip_link` 拼写；链上是否有非 `revolute`/`prismatic` 的关节（如 `floating` 会破坏链）。验证：用 `urdf_to_graphiz` 对照。根因：名字拼写 > 漏了 fixed 关节 > SRDF 未加载。

**故障 2：所有规划都立刻失败，日志提到 “collision with self”。** 层次：碰撞豁免。证据：RViz 里打开碰撞体显示，看是否相邻连杆被判为碰撞；检查 SRDF 的 `disable_collisions` 是否覆盖所有相邻对。验证：临时关闭自碰撞检查（**仅定位用**），若立刻能规划，说明是豁免缺失。根因：SRDF 生成时未覆盖全部相邻对，或 URDF 改了几何后 SRDF 没同步。

**故障 3：`Execute` 后 RViz 里动了，Gazebo/真机不动。** 层次：执行端配置。证据：`ros2 action list | grep follow_joint_trajectory` 看是否存在；`moveit_controllers.yaml` 的 `controller_names` 与 `action_ns`；`list_controllers` 是否 `active`。验证：手动发一次 `FollowJointTrajectory` Action，看控制器是否响应。根因：空 `controller_names`（假执行）> Action 命名空间不匹配 > 控制器未激活。

## 9. 常见误区

1. **“MoveIt2 会直接控制电机”** —— 错。它发轨迹 Action，执行由 `joint_trajectory_controller` 完成。混淆会导致“规划成功但机器不动”时查错方向。
2. **“规划失败就是算法不行”** —— 错。先查起始状态是否合法（与 `/joint_states` 一致）、目标是否真可达、碰撞场景是否过期、容差是否过严。**大多数失败是配置与场景问题**。
3. **“关节空间规划和笛卡尔规划差不多”** —— 错。前者容易成功但末端路径弯曲；后者路径直但可能无解。选哪种取决于工艺要求（如焊接要直线）。
4. **“SRDF 可以自动生成后不再管”** —— 错。自动生成只保证“能跑”，`disable_collisions` 的合理性需要人工审查，否则要么自撞、要么漏检。
5. **“规划成功就一定安全”** —— 错。还要校验时间参数化、限位一致性、执行端状态。工程上必须有“规划后校验 + 执行前确认”两道关。

## 10. 自测与面试

**概念题**：URDF 与 SRDF 的分工是什么？为什么不能把 SRDF 的内容写进 URDF？ **答案**：URDF 描述**物理与运动学**（几何、惯性、关节），对所有消费者（仿真、可视化、控制）通用；SRDF 描述**应用语义**（规划组、预设位姿、碰撞豁免），只对 MoveIt 有意义。写进 URDF 会污染通用模型（例如让 Gazebo 也忽略某些碰撞），且无法表达“同一机器人多种规划组划分”。推理要点：**通用描述与应用配置分离**。

**原理题**：为什么采样规划器“概率完备但不保证最优”？ **答案**：它在自由空间随机采样并连接，随着样本数趋于无穷，找到解的概率趋于 1（完备性）；但解的代价取决于采样序列，没有全局最优保证（RRT* 类通过重连渐近最优，代价是更多计算）。工程含义：多次尝试 + 合理 `planning_time` 比“一次跑很久”更有效。

**工程题**：给一条 6 轴臂设计“抓取-放置”的规划流程，说明每步用什么。 **答案**：① 预抓取位姿用**笛卡尔/位姿目标**（保证接近方向）；② 接近段用**笛卡尔直线**（避免侧向碰撞）；③ 夹取用**规划组 `gripper`** 的关节目标；④ 抬起与转运用**关节空间规划**（成功率高、速度快）；⑤ 放置前再切笛卡尔。要点：**按工艺约束选规划方式，不是全程一种**；每段都设速度缩放，接近段更慢。

**排障题**：规划成功率从 98% 突然掉到 40%，最近只改了 URDF 的一个 mesh。查什么？ **答案**：① 新 mesh 的碰撞体是否比原来大（凸包虚胖 → 窄通道失败）；② 是否新增了 link 但 SRDF 没加 `disable_collisions`（自撞）；③ 质量/惯量变化是否影响动力学可行性校验；④ 场景中是否残留了旧的碰撞体（`/monitored_planning_scene` 未清）。推理链：**变更点 → 几何 → 语义配置 → 场景状态**。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]（几何与限位）、[[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]（多机型）、[[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]（执行端）、[[01-机器人基础理论/04-机器人运动学/三维机械臂逆运动学数值解法]]（IK 与多解）、[[06-机器人控制与算法/07-运动规划算法/RRT与RRT星]]（采样规划）
- 下游：[[11-机器人应用与产品/04-移动操作机器人/移动操作机器人系统]]（底盘+臂协同）、[[09-AI与具身智能/07-具身智能应用/视觉抓取系统]]（抓取位姿到轨迹）、[[12-综合项目与工程案例/04-综合模拟案例/移动操作机器人系统设计案例]]（系统设计）
- 协作：[[07-ROS与机器人仿真/06-Rviz2可视化/RViz2可视化与插件]]（MotionPlanning 面板）、[[06-机器人控制与算法/03-轨迹规划/轨迹插值与速度规划]]（轨迹生成）、[[07-ROS与机器人仿真/01-ROS2基础/服务与动作通信]]（Action 语义）
- 跨模块：[[06-机器人控制与算法/05-机械臂控制/机械臂阻抗与导纳控制]]（接触阶段）、[[01-机器人基础理论/04-机器人运动学/标准DH参数法]]（绝对精度）
- 测试：[[10-机器人测试与验证/02-功能测试/机械臂精度测试]]（重复定位与绝对精度）

## 12. 参考资料

- MoveIt 2 官方文档：*Concepts / Tutorials（move_group、Planning Scene、SRDF、OMPL 配置）*，https://moveit.picknik.ai/ （访问日期 2026-12-03；参数文件布局以对应发行版为准）
- MoveIt 2 源码：https://github.com/moveit/moveit2 （访问日期 2026-12-03）
- OMPL 官方文档（采样规划器实现细节）：https://ompl.kavrakilab.org/ （访问日期 2026-12-03）
- 论文：*MoveIt: A Modern Robot Manipulation Platform*（用于理解架构设计取舍；具体版本差异待核实）
