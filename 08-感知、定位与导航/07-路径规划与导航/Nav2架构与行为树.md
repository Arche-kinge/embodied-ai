---
type: system
domain: 08-感知、定位与导航
level: intermediate
status: active
updated: 2026-12-03
---

# Nav2 架构与行为树（Navigation2 Architecture and Behavior Tree）

> 一句话：Nav2 把"从当前位姿走到目标位姿"拆成可替换的规划/控制/恢复服务器，用行为树把它们的调用顺序、失败重试与退出条件写成配置，而不是写死在代码里。

## 1. 为什么需要它

- 场景：仓库 AMR 从充电桩去 A-17 货架。途中地图已知，但可能有临时纸箱、有人横穿、目标点被占用、电量不足需要先回充。
- 没有框架时，工程师会写一个循环：算全局路径 → 跟踪 → 撞了就停。问题一：任一步失败整个循环卡死，没有分层重试；问题二：想"先清代价地图再重规划，两次失败后旋转脱困"，代码里就是 if-else 嵌套地狱；问题三：换一个规划器要改主循环。
- Nav2 的两个答案：**算法插件化**（planner/controller/recovery 都是 pluginlib 插件，换实现只改 YAML）+ **流程数据化**（调用顺序写在 BT XML 里，改流程不改 C++）。
- 与 MoveIt2 的区别：MoveIt2 面向机械臂高维构型空间与碰撞场景；Nav2 面向平面移动底盘的 2.5D 导航，核心输入是代价地图与 TF，核心输出是 `cmd_vel`。两者都以"插件 + 规划管线"为骨架，可对照 [[07-ROS与机器人仿真/07-机器人系统集成/MoveIt2运动规划框架]]。
- 与 ROS1 `move_base` 的区别：ROS1 是单进程 + costmap_2d 紧耦合；Nav2 是多个**生命周期节点（Lifecycle Node）** 组成的服务器群，可单独启停、可组合进同一进程，异常时能只重启一个服务器。

## 2. 前置知识与边界

- 依赖 ROS2 动作（Action）机制：对外核心动作是 `NavigateToPose`，feedback 上报剩余距离与恢复次数；同时依赖 TF2 的 `map → odom → base_link` 链，任何一环断掉 Nav2 立即停。
- 依赖代价地图：规划器看到的世界就是代价地图，不是原始点云；依赖定位提供 `map → odom`，定位跳变会让规划器认为机器人瞬移。
- 本笔记边界：讲清架构、生命周期、行为树语义、参数组织与排障；**不**推导 A*/Smac 的搜索细节（见下游），**不**推导 DWB/MPPI 的采样评价（见下游）。

## 3. 直观理解：把导航当成一条"带预案的流水线"

- 行为树（Behavior Tree, BT）是一棵**每秒被滴答（tick）若干次**的树。每个节点返回三种状态之一：`SUCCESS`、`FAILURE`、`RUNNING`。
- 控制节点（`Sequence`、`Fallback`）决定"下一个 tick 谁被执行"，叶子节点（`ComputePathToPose`、`FollowPath`）真正干活。
- 关键直觉：**BT 不保存执行历史，只保存节点状态**。它像一份值班表：每次查表都从根往下走，遇到 `RUNNING` 就记住位置，下次从那里继续。
- 类比：`Sequence` = "必须全部成功"（先算路径，再跟踪）；`Fallback` = "有一个成功就行"（先尝试正常导航，不行就恢复）；`RecoveryNode` = "带重试次数的 Fallback"。
- 手算小例子：主循环 `RateController(1 Hz) → RecoveryNode(retries=6) → [Sequence: ComputePath → FollowPath]`。若规划失败，`RecoveryNode` 记 1 次失败并 tick 恢复分支；恢复成功则重试次数不清零，直到整个子树 `SUCCESS` 才归零。因此"6 次"是**连续失败**的预算，不是总预算。

## 4. 服务器架构、生命周期与时间预算

### 4.1 服务器清单（Nav2 典型组成）

| 服务器 | 职责 | 关键输入 | 关键输出 |
|---|---|---|---|
| `bt_navigator` | 加载 BT XML、对外提供 `NavigateToPose` 等动作 | 目标位姿、BT 插件 | 动作 feedback/result |
| `planner_server` | 全局路径规划（NavFn/Smac 等插件） | 全局代价地图、起终点 | `nav_msgs/Path` |
| `controller_server` | 局部轨迹跟踪（DWB/MPPI 等插件） | 局部代价地图、路径、里程计 | `cmd_vel` |
| `behavior_server` | 恢复行为（spin/backup/drive_on_heading/wait） | 局部代价地图 | 临时 `cmd_vel` |
| `smoother_server` | 路径平滑与可行性修正 | 原始路径、代价地图 | 平滑路径 |
| `velocity_smoother` | 速度/加速度限幅 | 原始 `cmd_vel` | 限幅后 `cmd_vel` |
| `map_server` | 发布静态地图与 `map→odom` 初值（配 AMCL） | PGM/YAML | `OccupancyGrid` |
| `amcl` | 粒子滤波定位 | 激光、地图、TF | `map→odom` |
| `collision_monitor` | 独立安全层，按多边形区域急停/减速 | 激光/点云、`cmd_vel` | 安全 `cmd_vel` |

### 4.2 生命周期状态机（为什么"启动了却没动"）

- 每个服务器是 `nav2_core` 的生命周期节点，状态：`Unconfigured → Inactive → Active → Finalized`。
- `configure` 阶段读参数、建代价地图、加载插件；`activate` 阶段才创建订阅/发布并开始计算。
- 只有全部服务器 `Active`，`bt_navigator` 才会接受目标；否则动作被拒绝并返回错误码。
- 常见现象：`ros2 lifecycle get /controller_server` 显示 `inactive`，Rviz 里地图有、路径没有、`cmd_vel` 为空。这不是算法问题，是编排问题。

### 4.3 频率与时间预算（决定"跟得上吗"）

设控制环频率 $f_c$（Hz），周期 $T_c = 1/f_c$（s），最大线速度 $v_{max}$（m/s），最大角速度 $\omega_{max}$（rad/s），则每周期允许的最大位移与转角：

$$\Delta s_{max} = v_{max} T_c,\qquad \Delta\theta_{max} = \omega_{max} T_c$$

- 物理意义：$T_c$ 是控制器"看一次世界"的间隔。若 $v_{max}=1.0$ m/s、$f_c=20$ Hz，则 $\Delta s_{max}=5$ cm，与 5 cm 分辨率的代价地图同量级，属于合理配置；若 $f_c=5$ Hz，则单周期走 20 cm，等于"闭着眼走 4 个格子"，必撞。
- 规划频率 $f_p$ 受单次规划耗时 $t_p$ 限制：$f_p \le 1/t_p$。Nav2 中 `expected_planner_frequency` 只是期望值，实际由 `planner_frequency` 定时触发；若规划常超时，行为树会一直停在 `ComputePathToPose` 的 `RUNNING`。
- 时间预算分配（工程经验）：控制 20 Hz 占预算最大头，规划 1 Hz、代价地图更新 5 Hz、BT 滴答 100 Hz 量级都更轻；**BT 滴答很高但不做事**，它只是状态轮询。

## 5. 行为树：节点语义与默认导航树

### 5.1 常用 BT 节点

| 节点 | 类型 | 语义 | 典型用法 |
|---|---|---|---|
| `Sequence` | 控制 | 依次执行，任一 `FAILURE` 则整体 `FAILURE` | 先规划再跟踪 |
| `Fallback` | 控制 | 依次执行，任一 `SUCCESS` 则整体 `SUCCESS` | 主流程失败转恢复 |
| `RecoveryNode` | 控制 | 子树 + 恢复子树 + 重试次数 | `number_of_retries="6"` |
| `RateController` | 装饰 | 按 Hz 限制子节点 tick 频率 | 1 Hz 重规划 |
| `PipelineSequence` | 控制 | 前面的节点成功后并行保持 tick | 边跟踪边重规划 |
| `ComputePathToPose` | 叶子（动作） | 调 `planner_server` 的 `ComputePathToPose` 动作 | 全局规划 |
| `FollowPath` | 叶子（动作） | 调 `controller_server` 的 `FollowPath` 动作 | 轨迹跟踪 |
| `GoalUpdated` | 条件 | 目标是否变化 | 抢占式重规划 |
| `Spin` / `BackUp` / `Wait` / `ClearEntireCostmap` | 叶子（动作） | 调 `behavior_server` | 恢复 |

### 5.2 默认导航树（简化）

```mermaid
flowchart TD
    A[BT Navigator: NavigateToPose] --> B[RecoveryNode retries=6]
    B --> C[PipelineSequence]
    C --> D[RateController 1Hz]
    D --> E[ComputePathToPose]
    C --> F[FollowPath]
    B --> G[Sequence 恢复分支]
    G --> H[ClearEntireCostmap 局部]
    H --> I[ClearEntireCostmap 全局]
    I --> J[Spin]
    J --> K[BackUp]
    K --> L[Wait]
```

- 读图要点：主干是"规划 → 跟踪"，恢复分支挂在 `RecoveryNode` 上；只有主干 `FAILURE` 才 tick 恢复。
- `PipelineSequence` 让"重新规划"和"继续跟踪"并行：新路径没算出来前，控制器继续跟旧路径，避免停车。
- 恢复分支本身是 `Sequence`：清局部代价地图 → 清全局 → 旋转 → 后退 → 等待。任一步 `SUCCESS` 就结束恢复，回到主干。

### 5.3 XML 片段逐项解释

```xml
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="6" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <RateController hz="1.0">
          <ComputePathToPose goal="{goal}" path="{path}"
                             planner_id="GridBased"/>
        </RateController>
        <FollowPath path="{path}" controller_id="FollowPath"/>
      </PipelineSequence>
      <Sequence name="RecoveryActions">
        <ClearEntireCostmap name="ClearLocal" service_name="local_costmap/clear_entirely_local_costmap"/>
        <Spin spin_dist="1.57"/>
      </Sequence>
    </RecoveryNode>
  </BehaviorTree>
</root>
```

- `main_tree_to_execute`：指定入口树，一个 XML 可放多棵树复用。
- `{goal}`、`{path}`：**黑板（Blackboard）** 变量，节点间传数据的唯一样式；端口名写错不会编译报错，只会在运行时提示"端口未找到"。
- `number_of_retries`：连续失败预算；恢复成功后不清零，主干成功才清零。
- `spin_dist="1.57"`：旋转 90°，单位 rad；不是角度制。
- `planner_id` / `controller_id`：与 YAML 中插件实例名对应，写错会 `FAILURE` 而不是崩溃。

## 6. 数据流（一次导航的时序）

- 用户/RViz 发 `NavigateToPose(goal)` → `bt_navigator` 校验目标（是否在地图内、是否被占据）→ tick BT。
- `ComputePathToPose` → `planner_server` 读全局代价地图与 TF → 返回 `Path` 写入黑板。
- `FollowPath(path)` → `controller_server` 每个控制周期（20 Hz 量级）读局部代价地图、算速度、发 `cmd_vel`，同时回 feedback（剩余距离）。
- 跟踪失败或卡住 → BT 走恢复分支：`behavior_server` 执行 spin/backup，清代价地图，再回主干重规划。
- 结束 → 返回 result `SUCCEEDED`/`ABORTED`。
- 顺序不可交换：`FollowPath` 依赖 `path` 已在黑板上；`planner_server` 依赖 TF 中 `map→base_link` 可查。
- feedback 只用于展示与超时判断，**不参与控制**；控制闭环在 `controller_server` 内部。

## 7. 参数表（典型量级，非默认值）

| 参数 | 作用 | 典型量级 | 调大/调小影响 |
|---|---|---|---|
| `controller_frequency` | 控制环频率 | 10–20 Hz | 调大更平滑但吃 CPU；调小易画龙、撞障 |
| `planner_frequency` | 重规划频率 | 0.5–2 Hz | 调大响应快但 CPU 高；调小对动态障碍迟钝 |
| `bt_loop_duration` | BT 滴答周期 | 10 ms 量级 | 调大对抢占反应慢 |
| `default_bt_xml_filename` | 行为树文件 | `navigate_to_pose_w_replanning_and_recovery.xml` | 改流程不改代码的入口 |
| `expected_planner_frequency` | 规划器期望频率 | 1–20 Hz | 仅用于警告/统计，不影响实际调度 |
| `transform_tolerance` | TF 容忍延迟 | 0.1–0.5 s | 太小 TF 查询失败；太大会用过期位姿 |
| `goal_checker.xy_goal_tolerance` | 到点判据 | 0.1–0.25 m | 太小原地抖动；太早停离目标远 |
| `goal_checker.yaw_goal_tolerance` | 朝向判据 | 0.1–0.3 rad | 同上 |
| `progress_checker.movement_time_allowance` | 无进展超时 | 10–30 s | 太小误判卡住；太大真卡住不恢复 |
| `max_robot_pose_search_dist` | 路径起点搜索范围 | 与局部代价地图尺寸同量级 | 太大会匹配到远端路径 |
| `recovery_plugins` | 恢复插件列表 | spin/backup/wait 等 | 决定恢复动作集合 |
| `use_sim_time` | 是否用仿真时钟 | 仿真 true / 真机 false | 不一致会导致 TF 全过期、动作永不完成 |
| `goal_checker_plugin` | 到点判据插件 | `nav2_controller::SimpleGoalChecker` 等 | 换成 `StoppedGoalChecker` 可避免到点后仍滑行 |
| `failure_tolerance` | 控制失败容忍 | 0.1–0.3 s | 太小单帧超时即失败；太大会延迟发现真故障 |

## 8. 实验（无硬件，Gazebo + TB3 仿真）

- 目标：观察 BT 在"目标被障碍占据"和"通道被临时封死"两种情况下如何切换恢复分支。
- 环境：Ubuntu 22.04 + ROS2 Humble + `nav2_bringup` + `turtlebot3_gazebo`（版本以官方文档为准）。
- 启动：
```bash
# Linux
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
# Windows PowerShell（WSL2 内执行同一命令）
wsl ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```
- 检查服务器状态：
```bash
ros2 lifecycle get /bt_navigator        # 期望 active
ros2 lifecycle get /controller_server   # 期望 active
ros2 topic hz /cmd_vel                  # 期望 ≈ controller_frequency
```
- 发目标（Rviz 用 "2D Goal Pose"，或命令行）：
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}}" --feedback
```
- 预期输出：先打印 `distance_remaining` 递减，`number_of_recoveries` 为 0；故意把目标设在墙内，则 `number_of_recoveries` 递增、`cmd_vel` 出现旋转分量，最终 result 为 `ABORTED` 或 `SUCCEEDED`（取决于容差）。
- 成功判据：①所有服务器 `active`；②`cmd_vel` 频率与 `controller_frequency` 偏差 <20%；③BLACKBOARD 中 `path` 长度有限且随目标变化；④恢复次数可解释。
- 停止：`Ctrl+C`；残留进程用 `ros2 node list` 核对后 kill。
- 标注：【仿真验证】。

## 9. 指标（测试工程师视角）

- 导航成功率 $P_s = N_{succ}/N_{total}$，正常场景应接近 1.0，动态障碍场景允许下降，但需给出场景定义。
- 路径长度比 $R_L = L_{actual}/L_{ref}$，$L_{ref}$ 为同场景静态最优路径长度；正常 1.0–1.2，持续 >1.5 说明重规划频繁或代价地图膨胀过大。
- 到点时间 $T_{goal}$ 与理论时间 $T_{ref}=L_{ref}/v_{cmd}$ 之比，正常 1.1–1.5；恢复密度 $r = N_{recovery}/T_{goal}$（次/分钟），>1 说明环境或参数有问题，不是"恢复机制在工作"。
- 控制平滑度：`cmd_vel` 角速度的差分（jerk 近似）超阈值次数；突跳通常来自 TF 跳变或代价地图突变。

## 10. 故障表：现象 → 层次 → 证据 → 验证

| 现象 | 可能层次 | 证据 | 验证方法 |
|---|---|---|---|
| 发目标立即被拒 | 生命周期 | `ros2 lifecycle get` 非 active | 逐个 `get`；看 bringup 日志哪个 `configure` 失败 |
| 有地图无路径 | 规划/代价地图 | `planner_server` 报 "start outside map" 或 "no valid path" | 看全局代价地图是否有 lethal 包围起点 |
| 路径有但不动 | 控制/TF | `cmd_vel` 为空或恒 0 | `ros2 topic echo /cmd_vel`；`tf2_echo map base_link` |
| 原地反复旋转 | BT 恢复循环 | `number_of_recoveries` 持续增长 | 看恢复分支是否每次立即失败（如 `backup` 距离过大） |
| 走到一半停住 | 进度检查 | 日志 "Failed to make progress" | 调 `movement_time_allowance`；检查是否被动态障碍围住 |
| 全程"瞬移"重规划 | 定位跳变 | AMCL 协方差暴涨、路径突变 | 对照 `map→odom` 是否跳变 |

- 排查顺序固定：**时钟 → TF → 生命周期 → 代价地图 → 规划/控制 → BT**。前两层错，后面全是噪声。

## 11. 常见误区

1. "Nav2 是一个节点"——错，是一组生命周期服务器 + 一个 BT 执行器，可分布部署。
2. "调大恢复重试次数能提高成功率"——错，恢复是兜底不是能力；重试多只说明主流程不健康。
3. "行为树是状态机"——不完全对，BT 无历史状态、每 tick 从根重走，与 FSM 的显式转移语义不同。
4. "planner_frequency 越高越好"——错，规划有耗时，超频只会让 BT 长期 `RUNNING` 且吃满 CPU。
5. "改导航行为必须改 C++"——多数情况只需改 BT XML 与 YAML 插件配置。
6. "仿真能跑真机就能跑"——真机的 TF 延迟、轮子打滑、定位漂移在仿真里都被理想化了。

## 12. 自测（4 题，附解析）

**Q1（概念）** `Sequence` 与 `Fallback` 的返回值规则有何不同？为什么默认树主干用 `Sequence`、恢复分支也常用 `Sequence`？
答：`Sequence` 是"与"——子节点依次执行，遇 `FAILURE` 立即返回 `FAILURE`，全 `SUCCESS` 才 `SUCCESS`；`Fallback` 是"或"——遇 `SUCCESS` 立即返回。主干用 `Sequence` 表达"规划成功**且**跟踪成功才算导航成功"；恢复分支用 `Sequence` 是因为恢复动作有先后依赖（先清图再旋转），且希望全部执行完。

**Q2（原理）** 控制频率 10 Hz、最大速度 1.2 m/s、代价地图分辨率 0.05 m，单周期最多跨几个格子？说明为什么这会影响避障。
答：$\Delta s = 1.2 \times 0.1 = 0.12$ m，$0.12/0.05 \approx 2.4$ 个格子。即控制器两次决策之间机器人可前进约 2.4 格，若障碍物只占 1 格且突然出现，理论上可"跳过"检测窗口。对策：提高频率、降低速度、增大膨胀半径或加碰撞监控层。

**Q3（工程）** 机器人能规划出路径但 `cmd_vel` 恒为 0，列出至少三条证据链并给出区分方法。
答：①控制器未激活 → `ros2 lifecycle get /controller_server`；②`FollowPath` 未收到有效路径 → 看 BT 日志与 `path` 话题；③速度平滑/碰撞监控把速度压成 0 → `ros2 topic echo` 对比 `cmd_vel` 上下游；④底盘驱动未订阅或 QoS 不匹配 → `ros2 topic info -v`。

**Q4（排障）** 同一地图同一目标，仿真成功率 100%，真机 60%，且失败多为"原地转圈后放弃"。你的排查路径？
答：先怀疑定位（`map→odom` 跳变导致路径起点错），再查局部代价地图是否被噪声点云糊满（导致 `FollowPath` 立刻失败进入恢复），再查轮子打滑使进度检查误判，最后查 `backup/spin` 参数在真实尺寸下是否安全。用 rosbag 录 TF + scan + cmd_vel + costmap 复现，逐层排除。

## 13. 关联

- 前置：[[07-ROS与机器人仿真/01-ROS2基础/服务与动作通信]]、[[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]
- 前置：[[08-感知、定位与导航/06-地图与建图/占据栅格地图]]、[[08-感知、定位与导航/05-定位与状态估计/AMCL蒙特卡洛定位]]
- 协作：[[08-感知、定位与导航/07-路径规划与导航/Costmap代价地图]]（规划器看到的世界）
- 下游：[[08-感知、定位与导航/07-路径规划与导航/全局规划器Smac]]、[[08-感知、定位与导航/07-路径规划与导航/局部控制器DWB与MPPI]]
- 下游：[[08-感知、定位与导航/07-路径规划与导航/动态避障与恢复行为]]
- 上游地图：[[08-感知、定位与导航/06-地图与建图/点云地图与OctoMap]]
- 系统集成：[[07-ROS与机器人仿真/07-机器人系统集成/机器人系统集成与启动编排]]
- 测试：[[10-机器人测试与验证/05-SLAM与导航测试/导航与SLAM测试方法]]
- 项目：[[12-综合项目与工程案例/02-仿真项目/Nav2自主导航项目]]

## 14. 参考资料

- Nav2 官方文档：<https://docs.nav2.org/>（访问日期 2026-12-03）
- Nav2 行为树节点说明：<https://docs.nav2.org/behavior_trees/index.html>（访问日期 2026-12-03）
- Macenski S. 等，*The Marathon 2: A Navigation System*，arXiv（访问日期 2026-12-03）
- 具体参数默认值随发行版变化，一律以官方文档与你所用版本的 `nav2_params.yaml` 为准，本笔记只给典型量级。
