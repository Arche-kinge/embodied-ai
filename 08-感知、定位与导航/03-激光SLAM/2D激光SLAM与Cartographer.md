---
type: system
domain: 08-感知、定位与导航
level: intermediate
status: active
updated: 2026-12-03
---

# 2D 激光 SLAM 与 Cartographer

> 用一台二维激光雷达加轮式里程计，在 CPU 上实时建出可导航的占据栅格地图——Cartographer 是这条路线里工程完整度最高的开源实现。
## 1. 为什么需要它
仓储 AMR、扫地机、巡检机器人最先落地的能力就是"扫一圈，出一张图"。输入只有两样：一帧几百到几千个 $(r,\theta)$ 测距点，和轮式里程计；输出是一张 $5\,\mathrm{cm}$ 分辨率的占据栅格地图，供 Nav2 做代价地图与定位。

朴素方案（帧间匹配 + 直接拼图）走 30 m 就明显歪：每帧 $1°$ 的角度误差，累积 100 帧就是墙的错位。Cartographer 把问题拆三层：**局部（local）**用连续扫描匹配把帧拼成**子图（submap）**，**全局（global）**用稀疏位姿调整把子图摆正，**回环（loop closure）**用分支定界在子图间做快速穷举确认闭环。
- 纯里程计建图：漂移无界，大场景回不到原点，地图不能用于导航。
- 纯粒子滤波（如 gmapping）：每个粒子一张地图，内存 $O(P\times N)$，大场景 CPU 扛不住。
- 只做 3D：算力与内存高一个量级，而室内地面平整时 2D 投影已足够。

与相似技术的区别：**Hector SLAM** 用高斯牛顿做帧到地图匹配、无回环保底，依赖高频激光；**Cartographer** 用子图 + 位姿图 + 分支定界，把建图变成稀疏优化，这是它能在大场景跑动的关键。
## 2. 前置知识与边界
- 前置：[[000-for_job/02-机器人/08-感知、定位与导航/02-SLAM基础/SLAM工程原理]]（整体架构）、[[08-感知、定位与导航/06-地图与建图/占据栅格地图]]（log-odds 更新）、[[02-数学基础/02-线性代数/旋转与齐次变换]]（位姿复合）、[[02-数学基础/04-数值计算与优化/非线性优化与高斯牛顿法]]（匹配求解）。
- 依赖：[[08-感知、定位与导航/02-SLAM基础/位姿图优化与g2o]]（全局优化模型）、[[08-感知、定位与导航/02-SLAM基础/回环检测与重定位]]（闭环约束）、[[04-硬件与传感器/05-编码器与里程计/轮式里程计与标定]]（初值与协方差）。
- 适用：地面平整的单层室内/厂区，有墙、货架、设备等结构，扫描面水平。
- 不适用：多层楼梯（投影会把上下层压在一起）、玻璃幕墙/镜面（测距失效）、纯空旷场地（退化）、强动态人流（拖影）。
## 3. 直观理解
把建图想成**贴瓷砖**：每块瓷砖是一个子图，由连续约 90 帧扫描"焊"在一起。焊的过程是：新帧进来先按里程计猜位置，再在这个位置附近做**相关性搜索**（把扫描投到子图上，数多少点落在占据格，得分最高者胜），得到精确相对位姿后把扫描写进概率栅格。子图满了就"封板"，成为位姿图的一个节点。走完一圈回到起点，新扫描与**旧子图**做全局搜索（分支定界），确认"确实回到了这块瓷砖旁"，加一条回环边；最后把所有子图位姿一起优化，地图整体对齐。
为什么不用梯度优化？因为概率栅格是**离散、不可导**的，梯度法无从下手；暴力穷举又太慢。分支定界就是"聪明地穷举"：把搜索空间建成树、用上界剪枝，实测比暴力快 2–3 个数量级。
## 4. 原理与数学
### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $\mathbf{h}_k$ | 第 $k$ 帧扫描点集（激光系） | m |
| $\xi=(\xi_x,\xi_y,\xi_\theta)$ | 扫描在子图坐标系下的位姿 | m, rad |
| $M$ | 子图概率栅格，$M(x,y)\in[0,1]$ 或 log-odds | — |
| $S(\xi)$ | 位姿 $\xi$ 下的匹配得分 | — |
| $T_\xi$ | 由 $\xi$ 构成的变换 $T_\xi(p)=R_\xi p+t_\xi$ | — |
| $w$ | 栅格分辨率 | m/格 |
| $n$ | 子图内累积帧数 | 帧 |

### 4.2 匹配得分函数（核心）
$$
S(\xi)=\sum_{k=1}^{K} M_{\mathrm{smooth}}\!\left(T_\xi \mathbf{h}_k\right)
$$
- $T_\xi\mathbf{h}_k$：把第 $k$ 个点从激光系变到子图系（旋转 + 平移）。
- $M_{\mathrm{smooth}}$：**双线性插值**后的栅格值。为什么必须插值？离散栅格在格子边界不连续，直接取值会让 $S(\xi)$ 呈阶梯，梯度法与"爬山"搜索都会在平台区停滞；双线性插值把它变成 $C^0$ 连续、近似可导的曲面。
- 求和而非平均：点数多时绝对值大，便于跨帧比较；但点数变化会让阈值失配，所以跨场景判断常用**平均得分** $S(\xi)/K$。
物理意义：得分高 = 扫描落点大多落在"已知被占据"的格子上 = 位姿猜对了。这是**最大化**问题（与最小二乘的残差最小化对偶）。

### 4.3 分支定界（Branch and Bound）
搜索空间是三维 $(\xi_x,\xi_y,\xi_\theta)$，离散化后 $W_x\times W_y\times W_\theta$ 个候选；$W=30,W_\theta=60$ 时是 54000 次评分，每帧都做不可能。分支定界把搜索树按"角度层 + 平移层"组织，每个节点存一个**上界**：
$$
\overline{S}(\text{node})\ \ge\ S(\xi),\quad \forall \xi\in\text{node}
$$
上界用"节点覆盖区域内栅格最大值的和"计算（插值不会超过邻域最大值）。若某节点上界已低于当前最优得分，整棵子树剪掉。树按上界从大到小用优先队列 best-first 展开，**第一个到达的叶子就是全局最优**——这是它敢用于回环确认的正确性保证。工程上 `branch_and_bound_depth`（默认 7）控制层数：越深剪枝越狠、预处理越久。

### 4.4 子图与概率更新
每个子图是 $w=0.05$ m 的栅格，用 **log-odds** 累加：命中加 $l_{occ}>0$（典型 $+0.9$），穿过加 $l_{free}<0$（典型 $-0.7$），概率由 $p=\frac{1}{1+e^{-l}}$ 还原，再用 $[p_{min},p_{max}]$ 截断，防止单次观测永久锁死某格（动态物体的痕迹会被后续观测"洗掉"）。命中与穿过的绝对值**刻意不等**：激光"打到"比"穿过"更可信（穿过可能只是掠射或噪点）。

### 4.5 全局优化：子图位姿图
节点是子图位姿 $\Xi_i$；边有两类：**子图内约束**（同一子图内相邻扫描的相对位姿，信息矩阵来自匹配 Hessian）与**子图间约束**（回环产生的跨子图约束）。目标函数与 [[08-感知、定位与导航/02-SLAM基础/位姿图优化与g2o]] 完全同构：
$$
\arg\min_{\Xi}\ \sum_{ij}\left(\Xi_i^{-1}\Xi_j\ominus Z_{ij}\right)^{\top}\Omega_{ij}\left(\Xi_i^{-1}\Xi_j\ominus Z_{ij}\right)
$$
Cartographer 内部用 Ceres 而非 g2o，但模型一致；第一个子图固定（规范自由度），其余自由。

### 4.6 运动畸变补偿
激光转一圈要时间（10 Hz 时 100 ms），机器人在此期间移动了，一帧里的点其实来自不同位姿——**运动畸变**。有 IMU 时用 IMU 积分逐点去畸变；无 IMU 时用里程计做匀速假设插值（急转弯时明显变差）。不补偿的后果：高速直线时墙角"斜切"，转弯时墙呈弧形，匹配得分下降、地图发糊。
## 5. 内部实现与数据流

```mermaid
flowchart TD
    A[/scan/] --> B[SensorBridge 排序]
    C[/odom/] --> B
    D[/imu/] --> B
    B --> E[运动畸变补偿]
    E --> F[相关性扫描匹配]
    F --> G[位姿外推器]
    G --> F
    F --> H[插入子图 Submap2D]
    H --> I{子图满 90 帧?}
    I -- 否 --> A
    I -- 是 --> J[封板: 成为位姿图节点]
    J --> K[ConstraintBuilder 后台线程]
    K --> L[分支定界闭环搜索]
    L --> M{得分 > 阈值?}
    M -- 否 --> A
    M -- 是 --> N[加 inter-submap 约束]
    N --> O[位姿图优化 Ceres]
    O --> P[更新子图位姿 + 重建栅格]
    P --> Q[/map + submap_list/]
```

三个线程：**传感器回调**按时间戳排序 `/scan`、`/odom`、`/imu`（Cartographer 强制要求时间戳且近似同步）并做畸变补偿；**local SLAM（前台）**每帧一次匹配 + 插子图，必须实时（10 Hz 下 < 100 ms），不做回环；**global SLAM（后台）**在子图封板后跑约束搜索与位姿图优化，耗时数百毫秒到数秒，不影响前台出图。

| 参数 | 作用 | 典型值 | 调大/调小的影响 |
|---|---|---|---|
| `submaps.num_range_data` | 每个子图帧数 | 90 | 大：子图内漂移大、回环少；小：子图多、位姿图大、优化慢 |
| `submaps.resolution` | 栅格分辨率 | 0.05 m | 小：精度高、内存与耗时涨；大：匹配粗、细障碍丢 |
| `use_imu_data` | 是否用 IMU 去畸变 | true（有 IMU 时） | 关掉：转弯畸变明显 |
| `min_range` / `max_range` | 有效测距范围 | 0.1 / 30 m | 调小：抗噪但丢远处结构；调大：引入不可靠远点 |
| `missing_data_ray_length` | 无回波点假设距离 | 5–8 m | 大：空旷处 free 区大；小：空旷处地图收缩 |
| `constraint_builder.min_score` | 回环接受得分 | 0.55–0.65 | 大：漏回环；小：假阳性多 |
## 6. 工程实现
### 6.1 可运行的相关性扫描匹配（纯 numpy）
输入：一个已知"房间"点集（当子图）+ 一帧带噪扫描；输出各角度下的最优位移与得分。判据：真值附近出现明显得分峰值。
```python
import numpy as np
W = 0.05                                   # 栅格分辨率 m
rng = np.random.default_rng(1)
def make_wall(x0, y0, x1, y1, n=400):      # 造墙：两点间均匀采样
    t = np.linspace(0, 1, n)
    return np.stack([x0 + (x1-x0)*t, y0 + (y1-y0)*t], axis=1)
room = np.vstack([make_wall(0,0,8,0), make_wall(8,0,8,6), make_wall(8,6,0,6),
                  make_wall(0,6,0,0), make_wall(4,3,5,3,60), make_wall(5,3,5,3.8,60)])
lo = room.min(axis=0) - 1.0                # 转成栅格：占据=1
shape = ((room.max(axis=0) + 1.0 - lo) / W).astype(int) + 1
grid = np.zeros(shape)
idx = ((room - lo) / W).astype(int)
grid[idx[:,0], idx[:,1]] = 1.0
def sample(g, p):                          # 双线性插值取值（越界钳到边界）
    f = (p - lo) / W - 0.5
    i0 = np.floor(f).astype(int); t = f - i0
    out = np.zeros(len(p))
    for dx in (0, 1):
        for dy in (0, 1):
            ii = np.clip(i0[:,0]+dx, 0, g.shape[0]-1)
            jj = np.clip(i0[:,1]+dy, 0, g.shape[1]-1)
            out += (t[:,0] if dx else 1-t[:,0]) * (t[:,1] if dy else 1-t[:,1]) * g[ii,jj]
    return out
scan = room[::4] + rng.normal(0, 0.01, (len(room[::4]), 2))
def score(scan, dx, dy, dth):
    c, s = np.cos(dth), np.sin(dth)
    R = np.array([[c, -s], [s, c]])
    return sample(grid, scan @ R.T + np.array([dx, dy])).mean()
for dth in (-0.02, 0.0, 0.02):             # 三重穷举 = 分支定界的暴力版
    best = max(((score(scan, dx, dy, dth), dx, dy)
                for dx in np.arange(0.00, 0.21, 0.05)
                for dy in np.arange(-0.15, 0.06, 0.05)))
    print(f"dth={dth:+.2f} best={best[0]:.3f} at dx={best[1]:.2f}, dy={best[2]:.2f}")
```
- `sample` 的双线性插值让得分曲面连续，否则会出现"整片 0 分平台"，搜索停滞。
- 三重循环共 $5\times5\times3=75$ 次评分；真实搜索窗 $30\times30\times60$ 靠分支定界压到几千次。
- 把噪声 $\sigma$ 从 0.01 调到 0.05，可看到峰值变平——这就是"噪声大时匹配退化"的直观演示。
运行：Windows `python corr_match.py`；Linux `python3 corr_match.py`。

### 6.2 最小配置与启动
```lua
-- demo_2d.lua（节选，字段名以官方文档为准）
return {
  map_builder = {
    use_trajectory_builder_2d = true,
    pose_graph = { constraint_builder = { min_score = 0.60 },
                   optimize_every_n_nodes = 90 },
  },
  trajectory_builder = { trajectory_builder_2d = {
      use_imu_data = false, min_range = 0.1, max_range = 30.0,
      missing_data_ray_length = 5.0,
      submaps = { num_range_data = 90, resolution = 0.05 },
      motion_filter = { max_time_seconds = 5, max_distance_meters = 0.2,
                        max_angle_radians = 0.017 } } },
}
```
启动：Linux `ros2 launch cartographer_ros demo_backpack_2d.launch.py`；Windows 在 WSL2 内 `wsl ros2 launch cartographer_ros demo_backpack_2d.launch.py`。诊断 bag：`ros2 run cartographer_ros cartographer_rosbag_validate -bag_filename my.bag`。
`max_distance_meters = 0.2` 是**运动滤波**：位移小于 20 cm 的帧直接丢弃，省算力又降冗余。太小（每帧都处理，CPU 爆）太大（信息丢失，快转时匹配失败）都不行。

### 6.3 落地检查清单（真实 AMR）
1. 雷达安装高度一致、水平（倾斜 > 2° 会把地面扫进来，产生"假墙"）。
2. 里程计先标定（轮径、轮距），否则局部匹配搜索窗要开很大。
3. TF 树完整：`map → odom → base_link → laser`，`odom` 由里程计发、`map` 由 SLAM 发。
4. 时间戳单调且同源（`use_sim_time` 一致），否则报"外推失败"。
5. 建图速度 < 0.5 m/s、转弯慢；建完存 `.pbstream`（含子图与位姿图），不是只存 `.pgm`。
## 7. 实验（无硬件可复现）
【仿真验证】目标：跑通建图 → 保存 → 复用 → 评估。
1. 装 `cartographer_ros` 与 `cartographer_ros_msgs`（版本与 ROS2 发行版匹配，以官方文档为准）。
2. 用 Gazebo 加载带回路的室内世界，或直接用公开 bag（如 `demo_backpack_2d.bag`）。
3. 启动 launch，RViz 里看 `/map` 与 `/submap_list`。
4. 走完一圈后 `ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"`。
5. 保存 `ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/tmp/map.pbstream'}"`。
6. 用 `pbstream` 跑 `pure_localization` 再走一遍，对比轨迹重复性。

成功判据：起点处的墙只有一层（无重影）；直角处无斜切；纯定位下位姿跳变 < 5 cm。停止方式：Ctrl+C 前务必先 `finish_trajectory`，否则尾段数据丢失。
【离线数据】`cartographer_rosbag_validate` 检查时间戳、TF、传感器完整性，是复现失败时的第一诊断工具。
## 8. 测试与故障排查
| 指标 | 定义 | 正常区间 | 异常含义 |
|---|---|---|---|
| 地图闭合误差 | 同一点两次经过的墙间距 | < 2 格（10 cm） | 大：回环未生效或里程计差 |
| 局部匹配得分 | $S(\xi)/K$ 均值 | > 0.7 | < 0.5：畸变未补偿/外参错/环境退化 |
| 回环数量 | inter-submap 约束数 | 与回路数同量级 | 为 0：阈值高或描述退化 |
| 单帧耗时 | local SLAM 一帧 | < 100 ms（10 Hz 雷达） | 超时：搜索窗过大/分辨率过细 |
| 内存 | 建图进程 RSS | 单层楼 < 2 GB | 暴涨：子图未裁剪或 bag 太长 |
| 位姿跳变 | 优化前后位姿差 | < 0.3 m/次 | 大：假回环 |

| 现象 | 可能层次 | 证据 | 验证方法 |
|---|---|---|---|
| 双层墙/重影 | 回环未闭合 | 回环约束数为 0 或极少 | 降 `min_score` 到 0.5 重跑；看 constraint_builder 日志 |
| 墙呈弧形、墙角斜切 | 运动畸变未补偿 | `use_imu_data=false` 且速度快 | 开 IMU 或降速重跑对比 |
| 地图整体旋转偏移 | 外参（laser→base）角度错 | 直行走廊也歪 | 量墙面与地图夹角；重标外参 |
| 建图中途"跳图" | 假回环被接受 | 某次优化后位姿跳变 > 0.5 m | 提高 `min_score`、加 `global_localization_min_score` |
| 报 `Failed to compute extrapolation` | 时间戳/TF 问题 | 时间戳回退或缺失 | `ros2 bag info`；查 `use_sim_time` |
| CPU 100% 但地图不更新 | 后台优化阻塞 | `optimize_every_n_nodes` 过小 | 调大到 90–150；查是否误开建图 |
| 空旷区域"长毛" | `missing_data_ray_length` 过大 | 远处无回波点被当 free | 调小到 3–5 m |

三个真实故障模式：
1. **IMU 未标定反而更差**：零偏大时 IMU 积分把扫描"拧"成麻花，得分从 0.8 掉到 0.4，开 IMU 比关更歪。修复：先标 IMU（见 [[10-机器人测试与验证/02-功能测试/组件测试/IMU测试]]），或暂时关掉。
2. **子图过多优化卡死**：`num_range_data` 设成 30，1000 帧出 33 个子图，回环组合爆炸，优化一次 > 3 s，前台丢帧。修复：恢复 90 并限制候选数。
3. **bag 加速回放导致时间戳错乱**：`-r 3` 时 local SLAM 处理不过来、队列积压、TF 外推失败。修复：`-r 1` 或 `--clock` 配 `use_sim_time:=true`。
## 9. 常见误区
1. **"分辨率越小越好"**：错。$1\,\mathrm{cm}$ 下内存与耗时涨 5 倍，而 2D 激光角分辨率根本支撑不了这个精度，收益为零；$5\,\mathrm{cm}$ 是工程折中。
2. **"建完图存 pgm 就够了"**：错。`.pgm+.yaml` 只是栅格快照，丢了子图与位姿图，无法纯定位与增量更新，要存 `.pbstream`。
3. **"Cartographer 只能建图"**：错。`pure_localization` 加载 `pbstream` 后只做定位，与 AMCL 二选一。
4. **"回环阈值越低越容易闭合"**：错。假阳性激增，一条错约束就能把整图拉歪，修复成本远高于漏一次。
5. **"2D 够用就不用 3D"**：部分错。地面不平、有坡道、多层货架时 2D 投影会压平不同高度，必须走 3D（见 [[08-感知、定位与导航/03-激光SLAM/3D激光SLAM与LOAM]]）。
## 10. 自测与面试
**Q1（概念）** 为什么用子图，而不把每帧直接塞进一张全局栅格？
答：① **一致性**：子图内的帧由连续匹配焊在一起，内部一致；直接写全局图，漂移会让同一面墙写成多层。② **可优化**：子图整体作为一个位姿图节点，优化只调几十个子图位姿，而不是几万个帧位姿，栅格内容不必重算，只按新位姿重投影。③ **计算**：相关性搜索在小子图内做，搜索空间小；分支定界的预处理只需针对单个子图。

**Q2（原理）** 分支定界为何能保证全局最优？上界怎么算？
答：按 best-first 展开搜索树，每个节点维护**可证明的上界** $\overline{S}$（该节点覆盖的所有位姿的得分都不可能超过它）。算法：预计算栅格的多层"最大值金字塔"（每层是下层 $2\times2$ 最大池化），节点区域直接查金字塔求和。因为双线性插值不超过邻域四格最大值，该和是真上界。优先队列保证当前最优叶子的得分不低于任何未展开节点的上界，故第一个弹出的叶子必为全局最优。`branch_and_bound_depth` 控制层数，越深剪枝越强。

**Q3（工程）** 3000 m² 仓库建图中途 CPU 打满、地图停更，怎么定位与优化？
答：① 先分前台/后台——`top -H` 看线程，local 超时查搜索窗与分辨率，global 超时查位姿图规模。② 查子图数（`/submap_list`），远超"帧数/90"说明 `num_range_data` 太小或运动滤波没开。③ 调参：`num_range_data` 回 90、`optimize_every_n_nodes` 到 120、`max_range` 30→20（远点贡献小但耗时大）、分辨率保持 0.05、关掉多余可视化。④ 仍不够则改 `pure_localization` + 离线建好的图，或分区域建图再拼。⑤ 确认是单核跑满还是内存换页（`free -h`），后者要裁子图。

**Q4（排障）** 建完图发现入口处两面墙错开 40 cm，其余正常。排查顺序与判据？
答：① 查回环约束：日志与 `/submap_list` 看入口附近有无 inter-submap 约束；无 → 阈值/搜索窗问题，把 `min_score` 从 0.6 降到 0.5 重跑。② 有约束但错开 → 该约束是假阳性或残差大，看优化后位姿跳变是否集中在入口。③ 查该处是否玻璃门/通道口（激光穿透或缺失），子图内容本身错。④ 查里程计：入口处是否打滑（地面材质变化、过门槛），看 `/odom` 与匹配位姿的偏差曲线。⑤ 判据：降阈值后闭合且别处不恶化 = 漏检；降阈值后别处出重影 = 假阳性风险，改用提高 `global_localization_min_score` + 增加子图重叠。⑥ 验收：闭环误差 < 2 格（10 cm）。
## 11. 关联
- 前置：[[000-for_job/02-机器人/08-感知、定位与导航/02-SLAM基础/SLAM工程原理]]、[[08-感知、定位与导航/06-地图与建图/占据栅格地图]]、[[04-硬件与传感器/02-激光雷达LiDAR/LiDAR测距原理与数据格式]]
- 上游：[[08-感知、定位与导航/02-SLAM基础/SLAM前端与数据关联]]（匹配与数据关联的一般框架）
- 下游：[[08-感知、定位与导航/03-激光SLAM/3D激光SLAM与LOAM]]（同思路的三维扩展）、[[08-感知、定位与导航/07-路径规划与导航/Nav2架构与行为树]]（消费地图）
- 协作：[[08-感知、定位与导航/02-SLAM基础/位姿图优化与g2o]]、[[08-感知、定位与导航/02-SLAM基础/回环检测与重定位]]、[[08-感知、定位与导航/05-定位与状态估计/AMCL蒙特卡洛定位]]
- 测试：[[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]]、[[10-机器人测试与验证/02-功能测试/组件测试/LDS雷达测试]]、[[10-机器人测试与验证/05-SLAM与导航测试/导航与SLAM测试方法]]
- 跨模块：[[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]、[[12-综合项目与工程案例/02-仿真项目/激光SLAM建图项目]]
## 12. 参考资料
- Hess W., Kohler D., Rapp H., Andor D.，*Real-Time Loop Closure in 2D LIDAR SLAM*，ICRA 2016（子图 + 分支定界原始论文）
- Cartographer 官方文档 https://google-cartographer.readthedocs.io/ ；ROS 封装 https://github.com/cartographer-project/cartographer_ros （访问 2026-12-03）
- 参数默认值随版本变化，**以官方文档与所装版本的 `trajectory_builder_2d.lua` 为准**；本文数值为【工程经验】量级。
- Grisetti G. 等，*Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters*（gmapping 对照）
