---
type: project
domain: 12-综合项目与工程案例
level: intermediate
status: active
updated: 2026-12-03
---
# Nav2 自主导航项目

> 项目目标：在有先验地图的环境中，让差速机器人完成“给定目标点自主导航”，并能量化成功率、碰撞率、恢复行为与延迟。
> 这是机器人测试工程师最常被问到的项目类型：**你不只要会跑，还要会证明它可靠。**

## 1. 项目范围

包含：

1. 地图加载与 AMCL 定位。
2. 代价地图（静态/障碍/膨胀）。
3. 全局规划（Smac/Navfn）与局部控制（DWB/MPPI）。
4. 行为树编排与恢复行为。
5. 指标采集、bag 记录、回归测试。

不包含：多机调度、真实硬件安全认证、复杂动态人群。

## 2. 前置知识

- Nav2 架构：[[08-感知、定位与导航/07-路径规划与导航/Nav2架构与行为树]]
- 代价地图：[[08-感知、定位与导航/07-路径规划与导航/Costmap代价地图]]
- 全局规划：[[08-感知、定位与导航/07-路径规划与导航/全局规划器Smac]]
- 局部控制：[[08-感知、定位与导航/07-路径规划与导航/局部控制器DWB与MPPI]]
- 定位：[[08-感知、定位与导航/05-定位与状态估计/AMCL蒙特卡洛定位]]
- 地图：[[12-综合项目与工程案例/02-仿真项目/激光SLAM建图项目]]

## 3. 系统架构

```mermaid
flowchart TB
  GOAL[目标点] --> BT[Nav2 行为树]
  BT --> PLANNER[Planner Server]
  BT --> CONTROLLER[Controller Server]
  BT --> RECOVERY[Recovery Server]
  MAP[map_server] --> COST[Costmap 2D]
  SCAN[/scan/] --> COST
  AMCL[AMCL] -->|map→odom| TF[TF]
  COST --> PLANNER
  COST --> CONTROLLER
  PLANNER -->|path| CONTROLLER
  CONTROLLER -->|cmd_vel| BASE[底盘]
  BASE --> SCAN
  BT -->|feedback| MON[监控/日志]
```

## 4. 配置要点

### 4.1 地图与定位

```yaml
amcl:
  ros__parameters:
    use_sim_time: true
    alpha1: 0.2      # 旋转噪声
    alpha2: 0.2
    alpha3: 0.2      # 平移噪声
    alpha4: 0.2
    laser_model_type: likelihood_field
    max_particles: 2000
    min_particles: 500
    update_min_d: 0.25   # 移动多少米更新
    update_min_a: 0.2    # 转动多少弧度更新
```

参数含义：

- `alpha*`：运动模型噪声，仿真中可小，真实中偏大。
- `max/min_particles`：粒子数，越多越稳但越耗 CPU。
- `update_min_*`：更新阈值，太小会频繁计算，太大定位滞后。

### 4.2 代价地图

```yaml
local_costmap:
  ros__parameters:
    update_frequency: 5.0
    width: 3
    height: 3
    resolution: 0.05
    robot_radius: 0.22
    plugins: ["obstacle_layer", "inflation_layer"]
```

关键：`robot_radius` 必须与真实/仿真外形一致；`inflation_radius` 要大于机器人半径，避免贴墙。

### 4.3 规划与控制

- 全局：Smac 2D（考虑运动学）或 Navfn（简单）。
- 局部：DWB（采样）或 MPPI（采样+最优控制）。
- 控制频率：通常 10–20 Hz；规划频率 1–5 Hz。

### 4.4 行为树

默认 `navigate_to_pose` 树已包含：规划 → 跟随 → 恢复。恢复行为：

1. 清除局部代价地图。
2. 原地旋转。
3. 后退。
4. 等待。

## 5. 运行

```bash
# 终端 1：仿真
ros2 launch my_diffbot bringup.launch.py

# 终端 2：Nav2
ros2 launch nav2_bringup bringup_launch.py \
  map:=/home/user/maps/my_map.yaml use_sim_time:=true

# 终端 3：RViz2（Nav2 配置）
ros2 launch nav2_bringup rviz_launch.py

# 终端 4：给目标（RViz2 的 2D Goal Pose，或 CLI）
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"
```

## 6. 测试矩阵

| 场景 | 变量 | 次数 | 指标 |
|---|---|---|---|
| 静态空旷 | 起点/终点 | 10 | 成功率、耗时、路径长度 |
| 窄通道 | 通道宽度 | 10 | 碰撞率、是否卡住 |
| 动态障碍 | 行人速度/方向 | 20 | 避障成功率、最小距离 |
| 定位退化 | 长走廊 | 10 | 定位误差、恢复次数 |
| 目标不可达 | 墙内目标 | 5 | 是否安全失败 |
| 低电量/超时 | 人为注入 | 5 | 降级行为 |

## 7. 指标计算

| 指标 | 公式 | 说明 |
|---|---|---|
| 导航成功率 | 成功 / 总数 | 超时算失败 |
| 碰撞率 | 碰撞次数 / 总次数 | 需定义碰撞阈值 |
| 路径长度比 | 实际路径 / 最短路径 | > 1.5 说明绕行过多 |
| 平均耗时 | $\frac1N\sum t_i$ | 与路径长度一起看 |
| 恢复触发率 | 恢复次数 / 任务数 | 越高越不鲁棒 |
| 定位误差 | RMSE | 与真值比较 |
| 控制延迟 | cmd_vel 到 odom 响应 | 端到端 |

## 8. 故障排查

| 现象 | 可能层次 | 证据 | 验证 |
|---|---|---|---|
| 规划失败 | 代价地图/目标 | costmap 可视化 | 目标是否在障碍内 |
| 原地打转 | 局部控制器/定位 | cmd_vel 与 odom | 回放 bag |
| 贴墙 | 膨胀半径 | costmap | 增大 inflation |
| 定位跳变 | AMCL/激光 | 粒子云 | 重置定位 |
| 到点不停 | 容差/控制 | 位姿差 | 调 xy_goal_tolerance |
| 频繁恢复 | 路径不可行 | BT 日志 | 换规划器/地图 |
| 速度抖动 | 控制频率/QoS | 时间戳 | 检查延迟 |

## 9. 一次完整实验记录（示例）

**目的**：验证窄通道场景下的导航鲁棒性。

**条件**：通道宽 0.9 m，机器人半径 0.22 m，速度 0.3 m/s，10 次往返。

**结果**：成功 8/10；2 次在入口处触发原地旋转后成功；无碰撞；平均耗时 42 s。

**分析**：入口处代价地图膨胀导致可行宽度不足，恢复行为有效但耗时。建议把 `inflation_radius` 从 0.55 降到 0.45，复测。

**结论**：当前配置可用于演示，不建议用于更窄通道；需在真实场景验证。

## 10. 复盘

1. 你的成功率为多少？分母是什么？
2. 失败案例的根因分布是什么？
3. 哪个参数最敏感？你怎么证明？
4. 如果换真实机器人，哪些仿真假设会失效？

## 11. 关联

- Nav2：[[08-感知、定位与导航/07-路径规划与导航/Nav2架构与行为树]]
- 测试：[[10-机器人测试与验证/05-SLAM与导航测试/导航与SLAM测试方法]]
- 故障：[[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]
- 路线：[[12-综合项目与工程案例/02-仿真项目/00-综合项目路线]]
