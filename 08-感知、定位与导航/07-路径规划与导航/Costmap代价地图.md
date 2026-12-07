---
type: system
domain: 08-感知、定位与导航
level: intermediate
status: active
updated: 2026-12-03
---

# Costmap 代价地图（Costmap / Costmap 2D）

> 一句话：把"哪里能走、哪里不能走、哪里走了会危险"量化成一张 0–255 的栅格，规划器与控制器都在这张图上做决策。

## 1. 为什么需要它

- 场景：AMR 要穿过 1.2 m 宽的货架通道。原始激光点云只是"一堆点"，规划器无法直接消费；而"能走/不能走"的二值地图又太粗暴——贴墙 1 cm 走和走通道中心，安全裕度完全不同。
- Costmap 的做法：在同一张栅格上叠加**多层信息**（静态地图、实时障碍、膨胀、体素），把"距离障碍物的远近"编码成代价，让规划器在"最短"和"最安全"之间做连续权衡。
- 没有代价地图会怎样：①规划器只能做几何碰撞检测，无法表达"离墙太近"的软约束；②无法把多传感器（激光、深度、超声波）统一到同一坐标系与同一时间基准；③无法做"清除误检障碍"这类在线维护。
- 与占据栅格地图（Occupancy Grid）的区别：占据栅格是**建图结果**（概率化的静态环境，见 [[08-感知、定位与导航/06-地图与建图/占据栅格地图]]）；代价地图是**导航运行时视图**，包含膨胀、实时障碍、滚动窗口，且随机器人移动不断重算。代价地图的静态层通常就是占据栅格地图。
- 与点云地图的区别：点云/OctoMap 是 3D 稀疏表示，代价地图是 2D（或 2.5D 投影）稠密栅格，**分辨率更低但查询 O(1)**。

## 2. 前置知识与边界

- 前置：占据栅格与 log-odds 更新（概率如何变成 0–100 的占据值，见占据栅格地图笔记）；TF2 坐标变换——每一层都必须在同一 `global_frame` 下对齐。
- 前置：机器人 footprint（多边形轮廓）与运动学约束，见移动机器人底盘构型笔记；输入数据质量取决于点云滤波与地面分割。
- 边界：本笔记讲 2D 代价地图的图层、代价函数、参数与调参；3D 体素表示与 OctoMap 见 [[08-感知、定位与导航/06-地图与建图/点云地图与OctoMap]]；规划算法本身见下游。

## 3. 直观理解：一张"热力图"

- 想象一张方格纸，每个格子填一个 0–255 的数：
  - `0`：自由空间，放心走；
  - `1–252`：有代价，离障碍越近数越大（"贴着墙走要扣分"）；
  - `253`：内切障碍（inscribed）——机器人的内切圆已经碰到障碍，几何上不可通行；
  - `254`：致命障碍（lethal）——格子本身被占据；
  - `255`：未知（no information）——没观测过，通常按障碍处理或按参数决定。
- 规划器（A*/Smac）在栅格上做代价累加：路径代价 = 长度代价 + 代价地图惩罚。于是"绕远但走中间"会赢过"抄近路贴墙"。
- 手算：两个格子到目标距离相同，一个代价 0，一个代价 200。若规划器用 $g = \text{step} + \alpha \cdot c/255$（$\alpha$ 为代价权重），取 $\text{step}=1$、$\alpha=1$，则后者单步代价 $1+0.78=1.78$，规划器自然绕开。

## 4. 图层结构与代价模型

### 4.1 分层组合（plugin 顺序即覆盖顺序）

- `static_layer`：读 `map_server` 的地图，把 0–100 占据值映射为代价值；`map→odom` 之外的漂移会让静态层与实时层错位。
- `obstacle_layer`：2D 激光/点云的 mark（标记）与 clear（清除），用射线追踪判断"这条线路上是空的"。
- `voxel_layer`：3D 点云体素化后投影到 2D，处理悬空障碍（桌沿、传送带）。
- `inflation_layer`：在障碍周围生成代价梯度，是"软约束"的来源。
- `range_sensor_layer` / `denoise_layer` / `keepout_layer`（第三方/可选）：超声波、去噪、禁行区。
- 组合规则：后加载的层覆盖先加载的层（同类取最大值或按插件语义），最终 master costmap 是各层的合成结果。

### 4.2 静态层：占据值 → 代价

设栅格占据概率为 $p\in[0,100]$（`OccupancyGrid` 的值），线性映射：

$$c_{static}(p) = \begin{cases} 0, & p < p_{free} \\ 254, & p > p_{occ} \\ 1 + \dfrac{251\,(p-p_{free})}{p_{occ}-p_{free}}, & \text{否则} \end{cases}$$

- $p_{free}$、$p_{occ}$ 为自由/占据阈值（典型 25 与 65，以你使用的版本参数为准）。
- 物理意义：概率越高代价越高，但只有超过阈值才视为致命；中间地带保留"可能是障碍"的模糊性。
- 注意：不同版本对 `254` 与 `253` 的分配有差异，写测试断言时应以本版本常量（`nav2_costmap_2d::LETHAL_OBSTACLE` 等）为准，不要硬编码魔法数字。

### 4.3 膨胀层：代价梯度（核心公式）

设某格到最近障碍的欧氏距离为 $d$（m），内切半径为 $r_{in}$（m，机器人内切圆半径），膨胀半径为 $r_{inf}$（m），代价缩放因子为 $\kappa$（`cost_scaling_factor`，量纲 1/m）：

$$c(d) = \begin{cases} 254, & d \le 0 \\ 253, & 0 < d \le r_{in} \\ \left\lceil 252 \cdot e^{-\kappa (d - r_{in})} \right\rceil, & r_{in} < d \le r_{inf} \\ 0, & d > r_{inf} \end{cases}$$

- 来源：Nav2 `InflationLayer` 的实用形式，指数衰减使代价随距离平滑下降，避免"悬崖式"代价导致路径抖动；具体实现细节以官方源码为准。
- $r_{in}$ 由 footprint 决定：若给 `robot_radius`，则 $r_{in}=r_{robot}$；若给多边形 footprint，则 $r_{in}$ 为内切圆半径，外接圆半径对应 `inscribed_radius`/`circumscribed_radius` 的计算。
- $\kappa$ 的物理意义：衰减快慢。$\kappa$ 大 → 代价只在障碍附近很高，机器人倾向贴墙；$\kappa$ 小 → 高代价区域宽，机器人倾向走中间但可能"过度保守"。
- `r_inf` 必须大于 $r_{in}$，否则整个膨胀层退化为二值障碍。
- 数值例子：$r_{in}=0.22$、$r_{inf}=0.55$、$\kappa=3$，则 $d=0.30$ 时 $c=\lceil 252 e^{-3\times0.08}\rceil=\lceil 198.2\rceil=199$；$d=0.50$ 时 $c=\lceil 252 e^{-0.84}\rceil=\lceil 108.8\rceil=109$；$d=0.55$ 时 $c=0$。
- 通道可通行判据：通道净宽 $W$ 需满足 $W > 2(r_{robot} + d_{safe})$；若 `inflation_radius` 取 0.55 而通道 1.0 m，两侧膨胀重叠，通道被"封死"——这是最常见的规划失败原因。

### 4.4 障碍层：mark 与 clear 的距离参数

- `obstacle_max_range`（典型 2.5–3.5 m）：超过此距离的点不标记障碍。
- `raytrace_max_range`（典型 3.0–4.5 m）：沿射线清除的最大距离，应 ≥ 标记距离，否则"标了却清不掉"，出现幽灵障碍。
- 判据：`raytrace_max_range ≥ obstacle_max_range`，工程上常留 0.5 m 余量。

## 5. 数据流与更新时序

- 全局图用 `map`（与静态地图对齐）；局部图用 `odom`——滚动窗口若用 `map`，AMCL 修正会让障碍整体平移，控制器输出抖动。
- 排查口诀：**局部抖动看坐标系，全局错位看定位**。

```mermaid
flowchart LR
    A[map_server 静态地图] --> D[static_layer]
    B[激光 scan / 点云] --> E[obstacle_layer / voxel_layer]
    C[TF: map-odom-base_link] --> D
    C --> E
    D --> F[合成 master costmap]
    E --> F
    F --> G[inflation_layer]
    G --> H[global_costmap 发布]
    G --> I[local_costmap 滚动窗口]
    H --> J[planner_server]
    I --> K[controller_server]
    I --> L[collision_monitor]
```

- `update_frequency`（典型 5 Hz）：重算图层的频率；`publish_frequency`（典型 1–2 Hz）：发布 `OccupancyGrid` 的频率。二者不要混淆——发布慢不代表更新慢。
- `local_costmap` 是滚动窗口（`rolling_window: true`），尺寸通常 3–6 m，跟随机器人；`global_costmap` 覆盖整张地图，尺寸由地图决定。
- 时间戳：每层用自己的观测时间做 TF 变换；TF 过期时该层跳过更新并打警告，表现为"障碍物不刷新"。

```mermaid
sequenceDiagram
    participant S as 传感器
    participant O as obstacle_layer
    participant I as inflation_layer
    participant P as planner
    S->>O: LaserScan(t)
    O->>O: TF 到 global_frame, 标记/清除
    O->>I: 更新后的障碍栅格
    I->>I: 距离变换 + 指数代价
    I->>P: master costmap
    P->>P: 在代价图上搜索
```

## 6. 参数表（典型量级，非默认值）

| 参数 | 作用 | 典型量级 | 调大/调小影响 |
|---|---|---|---|
| `resolution` | 栅格边长 | 0.05 m（0.03–0.10） | 调小精度高但内存/耗时平方增长 |
| `update_frequency` | 图层重算频率 | 5 Hz | 调大响应快、CPU 高 |
| `publish_frequency` | 发布频率 | 1–2 Hz | 仅影响可视化/订阅者 |
| `robot_radius` | 圆形近似半径 | 0.2–0.35 m | 调大更保守，窄道不可行 |
| `footprint` | 多边形轮廓 | 如 `[[-0.3,-0.25],[0.3,-0.25],[0.3,0.25],[-0.3,0.25]]` | 比圆更精确，但计算量高 |
| `inflation_radius` | 膨胀半径 | 0.45–0.65 m | 太大会封死通道；太小易擦碰 |
| `cost_scaling_factor` | 代价衰减 $\kappa$ | 2–10（1/m） | 大→贴墙；小→走中间、绕远 |
| `obstacle_max_range` | 障碍标记距离 | 2.5–3.5 m | 太小看不到远处障碍 |
| `raytrace_max_range` | 射线清除距离 | 3.0–4.5 m | 小于标记距离会留幽灵障碍 |
| `observation_persistence` | 障碍保持时长 | 0（不保持）或数秒 | 调大可抗抖动，但会"记住"已消失障碍 |
| `track_unknown_space` | 未知区域是否按障碍 | true/false | true 更安全但探索受限 |
| `rolling_window` | 局部图是否滚动 | 局部 true | 局部图不滚动会跑出边界 |
| `width`/`height` | 局部窗口尺寸 | 3–6 m | 太小看不到绕行空间 |
| `transform_tolerance` | TF 容忍 | 0.2–0.5 s | 太小层更新被跳过 |
| `plugins` | 图层顺序 | 静态→障碍→膨胀 | 顺序错会让膨胀被实时障碍覆盖 |
| `subscribe_to_updates` | 是否订阅其他层的更新 | 一般 false | true 可做多机器人共享地图 |
| `always_send_full_costmap` | 是否每帧全量发布 | 一般 false | true 带宽高但便于调试 |

## 7. 工程实现（配置要点 + Python 合成实验）

- 局部图的 `global_frame` 必须是 `odom`（连续、无跳变），`robot_base_frame` 指向底盘；`rolling_window: true` 时用 `width/height` 定义窗口。
- `plugins` 列表顺序即覆盖顺序，`inflation_layer` 必须放最后，否则膨胀区会被实时障碍层覆盖出"洞"。
- `footprint` 顶点按顺/逆时针给出，必须凸或近似凸；自相交会让碰撞检测失效。
- `observation_sources` 的名字必须与下面的源名（如 `scan:`）逐字一致，写错则该源静默不生效——高频坑。

Python 合成实验：不依赖 ROS，直接复现膨胀公式，验证"通道是否被封死"。

```python
import numpy as np

res, W, H = 0.05, 2.0, 1.0          # 分辨率、通道长宽(m)
nx, ny = int(W/res), int(H/res)
grid = np.zeros((ny, nx))            # 0=自由
grid[:, 0] = grid[:, -1] = 254       # 两侧墙
r_in, r_inf, kappa = 0.22, 0.55, 3.0

ys = np.arange(ny)*res + res/2
xs = np.arange(nx)*res + res/2
d = np.minimum.outer(np.ones(nx), np.abs(ys-0.0))  # 到下墙距离
d = np.minimum(d, np.abs(H-ys)[:, None]*np.ones(nx))
cost = np.where(d <= r_in, 253,
        np.where(d <= r_inf, np.ceil(252*np.exp(-kappa*(d-r_in))), 0))
cost = np.maximum(cost, grid)
free_cols = np.all(cost < 253, axis=0)
print("通道净宽(m):", W)
print("可通行列数:", free_cols.sum(), "最窄处(m):", free_cols.sum()*res)
print("中心线代价:", cost[ny//2, nx//2])
```

- 输入：两侧墙、给定膨胀参数；输出：可通行宽度与中心线代价。
- 判据：可通行宽度应 ≥ 机器人宽度 + 2×安全余量；若为 0，说明 `inflation_radius` 相对通道过大，应先调小膨胀或收窄 footprint。
- 运行：Linux `python3 costmap_demo.py`；Windows PowerShell `python costmap_demo.py`。标注【理论推导】。

## 8. 实验（Gazebo/TB3，无硬件）

- 目标：观察静态层与障碍层的叠加、膨胀梯度、以及"幽灵障碍"的产生与清除。
- 启动：`ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False`。
- 查看代价地图：Rviz 添加 `Costmap`（topic `/global_costmap/costmap`）与 `Map`；或 `ros2 topic echo /local_costmap/costmap --once`。
- 步骤：①在机器人前方放一个箱子，观察局部图 1–2 s 内出现 lethal 与膨胀环；②移走箱子，观察 clear 生效时间（应在 1 个 `update_frequency` 周期量级）；③把机器人开到通道口，观察通道是否被封死。
- 预期：膨胀环呈指数衰减（远看颜色渐变），不是硬边；清除延迟 <0.5 s。
- 成功判据：障碍标记延迟 < 0.5 s；清除后无残留 lethal；通道中心代价 < 100。
- 标注【仿真验证】。

## 9. 指标

- 标记延迟 $t_{mark}$：障碍出现到代价地图出现 lethal 的时间，正常 < 0.3–0.5 s。
- 清除延迟 $t_{clear}$：障碍移走到 lethal 消失的时间，应 ≤ $t_{mark}$ 量级；显著更大说明 `raytrace_max_range` 不足或机器人未再观测到该区域。
- 幽灵障碍率：静态场景下 lethal 栅格数的时间方差，正常应趋近 0。
- 膨胀覆盖率：$A_{inf}/A_{free}$，即膨胀区占自由区比例；过高说明 $\kappa$ 太小或 $r_{inf}$ 太大。
- 规划可行性：同一目标下规划失败率，正常 < 5%；失败集中在窄通道说明膨胀参数与通道不匹配。
- 更新耗时：单次 `updateMap` 耗时，应 < $1/(2 f_{update})$，留一半余量。
- 障碍误检率：静态场景下被标记为 lethal 的非障碍栅格占比，正常应接近 0；点云噪声大时会明显上升。
- 分辨率敏感度：把 `resolution` 减半后规划成功率与耗时变化，用于判断当前分辨率是否够用。
- 参数一致性：`inflation_radius`、`robot_radius`、`footprint` 三者推导出的 $r_{in}$ 是否自洽，不自洽时任何调参都无意义。

## 10. 故障表

| 现象 | 可能层次 | 证据 | 验证方法 |
|---|---|---|---|
| 幽灵障碍（原地点云残留） | 障碍层清除 | `raytrace_max_range < obstacle_max_range` | 改大 raytrace；看 `observation_persistence` |
| 窄通道永远规划失败 | 膨胀层 | 通道中心代价 ≥253 | 打印代价图中心线；调小 `inflation_radius` 或 `cost_scaling_factor` |
| 贴墙擦碰 | 膨胀/footprint | 膨胀环过窄 | 增大 $r_{inf}$ 或改精确 footprint |
| 代价地图不更新 | TF/时钟 | 层日志 "TF timeout" | `ros2 run tf2_ros tf2_echo map base_link` |
| 全局与局部图矛盾 | 坐标系/时间 | 全局图静止、局部图实时 | 检查 `global_frame` 是否混用 map/odom |
| 内存暴涨 | 分辨率/窗口 | 栅格数 $= (W/r)(H/r)$ | 降分辨率或缩小窗口 |
| 定位跳变导致路径穿过墙 | 静态层错位 | `map→odom` 跳变 | 录 bag 对比 TF 与 costmap |
| 机器人"卡在自由空间" | footprint 过大 | 内切圆半径 > 通道半宽 | 用 `robot_radius` 与 footprint 交叉验证 |
| 膨胀区出现"洞" | 合成顺序 | 实时层把膨胀层覆盖 | 检查 `plugins` 顺序，膨胀放最后 |

## 11. 常见误区

1. "分辨率越小越好"——内存与更新耗时随 $1/r^2$ 增长，0.025 m 相对 0.05 m 是 4 倍。
2. "`inflation_radius` 就是安全距离"——它是代价梯度的影响半径，真正的几何安全由 footprint 与内切半径决定。
3. "代价地图等于地图"——它是运行时视图，含实时障碍与膨胀，会随机器人移动变化。
4. "清除靠重新建图"——清除靠射线追踪，依赖 `raytrace_max_range` 与观测。
5. "局部图用 map 坐标系更准"——滚动窗口用 map 会在定位修正时整体抖动，应用 odom。
6. "改完 YAML 立即生效"——多数参数需重启生命周期节点（`configure/activate`）才生效。

## 12. 自测（4 题，附解析）

**Q1（概念）** 253 与 254 分别代表什么？为什么需要区分？
答：254 是致命障碍（栅格被占据），253 是内切障碍（机器人内切圆已与障碍相交，几何上不可通行但栅格本身未必占据）。区分后，规划器可以用 253 表达"紧贴障碍的膨胀禁区"，而 254 表达真实障碍，便于碰撞检测与代价分级。

**Q2（原理）** $r_{in}=0.2$、$r_{inf}=0.6$、$\kappa=4$，求 $d=0.35$ m 处的代价。
答：$c=\lceil 252 e^{-4(0.35-0.2)}\rceil=\lceil 252 e^{-0.6}\rceil=\lceil 252\times0.5488\rceil=\lceil 138.3\rceil=139$。说明距离障碍 0.15 m 时仍有较高代价，规划器倾向绕开。

**Q3（工程）** 机器人总在通道口"犹豫"并最终放弃，给出三条最可能的参数原因与验证方法。
答：①`inflation_radius` 相对通道过大导致两侧膨胀重叠 → 打印通道中心线代价；②`cost_scaling_factor` 过小使高代价区过宽 → 临时调大观察是否改善；③footprint 外接圆过大（多边形顶点写错或未考虑载荷）→ 用 `robot_radius` 替换对比。三者都可用同一张代价图 + 规划失败日志验证。

**Q4（排障）** 仿真里障碍清除正常，真机上箱子搬走后地图仍显示障碍，如何定位？
答：先看 `raytrace_max_range` 是否小于实际观测距离（真机激光量程/安装高度不同）；再看机器人是否真的再次观测到该区域（清除依赖新观测）；再查 `observation_persistence` 是否设置过大；最后查时间同步与 TF 是否让该帧被丢弃。用 rosbag 录 `/scan` + `/local_costmap/costmap` 可复现。

## 13. 关联

- 前置：[[08-感知、定位与导航/06-地图与建图/占据栅格地图]]、[[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]
- 前置：[[01-机器人基础理论/06-机器人机构设计/移动机器人底盘构型]]（footprint 与运动学约束）
- 协作：[[08-感知、定位与导航/01-机器人感知/点云滤波与地面分割]]（障碍层输入质量）
- 上游：[[08-感知、定位与导航/07-路径规划与导航/Nav2架构与行为树]]（谁在用这张图）
- 下游：[[08-感知、定位与导航/07-路径规划与导航/全局规划器Smac]]、[[08-感知、定位与导航/07-路径规划与导航/局部控制器DWB与MPPI]]
- 相关：[[08-感知、定位与导航/06-地图与建图/点云地图与OctoMap]]（3D 体素 vs 2D 栅格）
- 测试：[[10-机器人测试与验证/05-SLAM与导航测试/导航与SLAM测试方法]]
- 项目：[[12-综合项目与工程案例/02-仿真项目/Nav2自主导航项目]]

## 14. 参考资料

- Nav2 Costmap 2D 官方文档：<https://docs.nav2.org/configuration/packages/configuring-costmaps.html>（访问日期 2026-12-03）
- `nav2_costmap_2d` 源码（InflationLayer/ObstacleLayer）：<https://github.com/ros-navigation/navigation2>（访问日期 2026-12-03）
- 具体默认值与阈值以你所用发行版为准；本笔记只给典型量级，不宣称是出厂默认值。
