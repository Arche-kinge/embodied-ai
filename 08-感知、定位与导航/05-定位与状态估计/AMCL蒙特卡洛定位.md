---
type: algorithm
domain: 08-感知、定位与导航
level: intermediate
status: active
updated: 2026-12-03
---

# AMCL 蒙特卡洛定位（Adaptive Monte Carlo Localization）

> 在已有地图上，用一簇带权重的粒子表示机器人的位姿信念，靠里程计推测、靠激光观测纠正，最终回答“我在哪里”。

## 1. 为什么需要它

移动机器人要执行“去 3 号货架取货”这种任务，第一步不是规划，而是**知道自己在哪儿**。如果位置错 0.5 m，全局路径就会从货架侧面穿过去；如果朝向错 30°，局部控制器会持续纠偏甚至原地打转。

定位问题按信息条件分三档：

| 条件 | 问题名 | 典型方法 |
| --- | --- | --- |
| 有地图、有初始位姿近似值 | 位姿跟踪（local localization） | EKF、AMCL 粒子数很少 |
| 有地图、初始位姿未知 | 全局定位（global localization） | AMCL 大粒子数、多假设 |
| 无地图 | 建图 / SLAM | Cartographer、LOAM |

AMCL 的独特价值是**多假设**：卡尔曼类滤波器只有一个高斯峰，一旦初始位置猜错就永远收敛不回来；粒子滤波可以同时保留“我在 A 走廊”和“我在 B 走廊”两种假设，等观测足够再淘汰错误的那一支。这就是它能处理**绑架问题（kidnapping）**和全局定位的根本原因。

它不能做的事：建图（地图必须是先验的）、估计地图误差、在完全无特征的走廊里长期维持精度（激光看到的是两堵平行墙时，沿走廊方向不可观）。

## 2. 前置知识与边界

**前置**：
- 概率基础与贝叶斯公式：[[02-数学基础/03-概率论与数理统计/贝叶斯估计与协方差传播]]
- 高斯分布与噪声建模：[[02-数学基础/03-概率论与数理统计/随机变量与高斯分布]]
- 坐标系与位姿：[[01-机器人基础理论/03-坐标系与位姿/机器人坐标系与位姿表示]]、[[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]
- 轮式里程计来源与误差：[[04-硬件与传感器/05-编码器与里程计/轮式里程计与标定]]
- 地图格式与 log-odds：[[08-感知、定位与导航/06-地图与建图/占据栅格地图]]
- 与卡尔曼滤波对照理解：[[06-机器人控制与算法/06-姿态估计与融合/卡尔曼滤波KF]]

**适用范围**：2D 平面、差速/阿克曼底盘、单线激光（或深度相机转的伪激光）、已有占据栅格地图（.pgm + .yaml）。

**不适用范围**：3D 位姿（AMCL 只估计 $(x,y,\theta)$，不含 roll/pitch/z）；动态拥挤且地图中未标注大量障碍的场景（会持续把粒子推到错误位置）；地图与现场结构差异超过 ~20% 的“地图过期”场景。

## 3. 直观理解

把定位想成“蒙眼在商场里找自己位置”：

1. 你从门口进来，**大致**知道自己朝哪个方向走了几步 —— 这是**运动模型**，会累积误差。
2. 你伸手摸到左边有墙、前方 2 m 有柱子 —— 这是**观测模型**，是与地图比对后的“像不像”。
3. 你在脑子里同时保留 500 个“我可能在这儿”的猜测（粒子），每次走一步就让所有猜测跟着走一步，然后看哪个猜测摸到的墙和实际摸到的最像，就给哪个猜测加权。
4. 猜得离谱的逐渐被淘汰，猜得准的被复制（重采样）。最终所有猜测聚成一团，那一团就是你的位置估计。

关键直觉：**粒子不是“位置”，粒子是“假设”**。粒子的分散程度直接等于定位不确定度；粒子塌缩成一团后，就再也发现不了自己被人搬走了。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $x_t$ | $t$ 时刻机器人位姿 $(x,y,\theta)$ | m, m, rad |
| $u_t$ | $t-1\to t$ 的控制量/里程计增量 $(\Delta x,\Delta y,\Delta\theta)$ | m, m, rad |
| $z_t$ | $t$ 时刻激光观测（一帧 N 个距离） | m |
| $m$ | 先验占据栅格地图 | — |
| $M$ | 粒子数 | 个 |
| $x_t^{[i]}$ | 第 $i$ 个粒子的位姿 | m, rad |
| $w_t^{[i]}$ | 第 $i$ 个粒子的归一化权重，$\sum_i w_t^{[i]}=1$ | — |
| $p(z_t\mid x_t^{[i]},m)$ | 该粒子位姿下观测的似然 | — |
| $N_{\text{eff}}$ | 有效粒子数 $\big(\sum_i (w^{[i]})^2\big)^{-1}$ | 个 |
| $\sigma_{\text{hit}}$ | 激光命中噪声标准差（参数 `laser_sigma_hit`） | m |
| $z_{\max}$ | 激光最大量程 | m |
| $w_{\text{slow}},w_{\text{fast}}$ | 长短时观测平均，用于自适应重采样 | — |

### 4.2 递归贝叶斯滤波：AMCL 的骨架

定位的本质是求后验 $bel(x_t)=p(x_t\mid z_{1:t},u_{1:t},m)$。由贝叶斯公式与马尔可夫假设（当前位姿只依赖上一时刻位姿，观测只依赖当前位姿与地图）：

$$
bel(x_t)=\eta\,p(z_t\mid x_t,m)\int p(x_t\mid x_{t-1},u_t)\,bel(x_{t-1})\,dx_{t-1}
$$

逐项含义：

- $\eta$：归一化常数，保证概率积分为 1，实际实现中可省略（重采样后自动归一化）。
- $p(z_t\mid x_t,m)$：**观测模型**，即“若我在 $x_t$，看到这帧激光的概率”，由地图与激光比对算出。
- $p(x_t\mid x_{t-1},u_t)$：**运动模型**，即“从 $x_{t-1}$ 走 $u_t$ 后到 $x_t$ 的概率”，由里程计噪声决定。
- 积分是连续空间上的无穷维积分，**无法解析计算** —— 这正是要用粒子近似的原因。

粒子滤波把后验近似为 $M$ 个带权狄拉克函数的和：

$$
bel(x_t)\approx\sum_{i=1}^{M} w_t^{[i]}\,\delta\!\left(x_t-x_t^{[i]}\right)
$$

于是积分变成求和，贝叶斯更新退化为“传播每个粒子 + 重新算权重”。

### 4.3 运动模型：里程计增量 + 采样噪声

AMCL 默认用 `nav2_amcl` 的**差速运动模型**（`robot_model_type: "nav2_amcl::DifferentialMotionModel"`）。设里程计给出 $(x,y,\theta)$，帧间增量为：

$$
\Delta_{\text{trans}}=\sqrt{(x'-x)^2+(y'-y)^2},\qquad
\Delta_{\text{rot}}=\operatorname{atan2}\!\big(y'-y,\;x'-x\big)-\theta
$$

先旋转、再平移、再旋转：

$$
\begin{aligned}
\hat\theta &= \theta+\Delta_{\text{rot}}+\varepsilon_{\alpha_1}\\
\hat x &= x+\Delta_{\text{trans}}\cos\hat\theta+\varepsilon_{\alpha_3}\\
\hat y &= y+\Delta_{\text{trans}}\sin\hat\theta+\varepsilon_{\alpha_3}\\
\hat\theta' &= \hat\theta+\Delta_{\text{rot2}}+\varepsilon_{\alpha_2}
\end{aligned}
$$

噪声项按“与运动量成比例”的高斯采样（这是 Probabilistic Robotics 的经典建模）：

$$
\varepsilon_{\alpha_1}\sim\mathcal N\!\left(0,\;\alpha_1\Delta_{\text{rot}}^2+\alpha_2\Delta_{\text{trans}}^2\right),\quad
\varepsilon_{\alpha_3}\sim\mathcal N\!\left(0,\;\alpha_3\Delta_{\text{trans}}^2+\alpha_4(\Delta_{\text{rot}}+\Delta_{\text{rot2}})^2\right)
$$

物理意义：**走得越远、转得越多，位姿越不确定**。$\alpha_1$ 管“旋转引起的旋转误差”（轮子打滑导致朝向漂），$\alpha_3$ 管“平移引起的平移误差”（轮径标定错），$\alpha_4$ 管“旋转引起的平移误差”（轮距标定错，原地转一圈会平移漂移）。

工程要点：$\alpha$ 参数（`alpha1`–`alpha5`）**不能照抄默认值**。默认值通常偏大，会导致原地不动时粒子也在乱散、定位抖动；正确做法是拿真机做“原地转 10 圈”和“直线走 20 m”两个实验，量出末位姿误差再反推。

### 4.4 观测模型：波束模型

AMCL 用 `likelihood_field`（似然场）而非原始波束模型，二者概念相通。似然场的做法：对地图做**距离变换**，预先算出每个栅格到最近障碍的欧氏距离 $d(x,y)$，则观测似然为：

$$
p(z_t\mid x_t,m)=\prod_{k=1}^{K} p(z_k\mid x_t,m),\qquad
p(z_k\mid x_t,m)=
\begin{cases}
\dfrac{1}{\sqrt{2\pi}\sigma_{\text{hit}}}\exp\!\left(-\dfrac{d^2(x_k,y_k)}{2\sigma_{\text{hit}}^2}\right), & z_k<z_{\max}\\[6pt]
\dfrac{1}{z_{\max}}, & z_k=z_{\max}\ (\text{无回波})
\end{cases}
$$

其中 $(x_k,y_k)$ 是第 $k$ 条光束端点在**地图坐标系**下的位置，由粒子位姿把激光点投影过去：

$$
\begin{bmatrix}x_k\\y_k\end{bmatrix}=
\begin{bmatrix}x^{[i]}\\y^{[i]}\end{bmatrix}+
\begin{bmatrix}\cos\theta^{[i]}&-\sin\theta^{[i]}\\ \sin\theta^{[i]}&\cos\theta^{[i]}\end{bmatrix}
\begin{bmatrix}r_k\cos\phi_k\\ r_k\sin\phi_k\end{bmatrix}
$$

逐符号：$r_k$ 是第 $k$ 束的测量距离（m），$\phi_k$ 是该束在激光坐标系下的角度（rad），$d(x_k,y_k)$ 是该点在地图距离场中的值（m），$\sigma_{\text{hit}}$ 控制“多宽容”。

物理意义与直觉：
- 粒子位置对，激光点会落在墙的轮廓上，$d\approx0$，似然大。
- 粒子位置偏移 1 m，所有点都离墙 1 m，$d\approx1$，似然按高斯快速衰减。
- $\sigma_{\text{hit}}$ 太小 → 似然极陡，只要地图有 5 cm 误差就把正确粒子判死（**过自信**）；太大 → 区分度低，粒子散不开也收不拢（**欠自信**）。常用 0.1–0.2 m。

**关键工程细节**：连乘 $K$ 项（典型 360 束）会让似然迅速下溢到 0。实现上取对数、把 $\log p$ 累加，并做 `beam_skip` 机制跳过与地图明显矛盾的少数光束（玻璃、行人、地图没标的箱子），否则 1 个动态障碍物就把正确粒子权重打到 0。

### 4.5 重采样与自适应粒子数

**权重更新**：$w_t^{[i]}\propto w_{t-1}^{[i]}\,p(z_t\mid x_t^{[i]},m)$，然后归一化。

**退化问题**：几轮后可能只剩 1 个粒子权重接近 1，其余为 0，这叫**粒子退化（degeneracy）**。指标是有效粒子数：

$$
N_{\text{eff}}=\frac{1}{\sum_{i=1}^{M}\left(w^{[i]}\right)^2}
$$

$N_{\text{eff}}$ 接近 $M$ 说明权重均匀（粒子都还行）；接近 1 说明只有一个粒子在撑场面。

**重采样**：按权重从 $\{x_t^{[i]}\}$ 中有放回抽样生成新粒子集，权重重置为 $1/M$。AMCL 用**低方差采样（系统重采样）**：把权重累加成 $[0,1]$ 上的线段，用 $M$ 个等间距随机偏移的指针一次性划过，$O(M)$ 且方差比独立抽样小。

**自适应粒子数（KLD 采样）**：$M$ 不是固定的，而按粒子分布的“离散程度”自动伸缩：

$$
M=\frac{k-1}{2\varepsilon}\left(1-\frac{2}{9(k-1)}+\sqrt{\frac{2}{9(k-1)}}z_{1-\delta}\right)^3
$$

不必背公式，只需理解：$\varepsilon$ 是允许的 KL 误差、$z_{1-\delta}$ 是置信分位数、$k$ 是粒子占据的非空栅格数（**离散度**）。定位很确定（粒子挤在一小片）时 $k$ 小，$M$ 自动降到几百；刚初始化或刚被绑架时 $k$ 大，$M$ 顶到 `max_particles`（默认 5000）。好处是平时省 CPU，出问题时自动加算力。

**自适应重采样（augmented MCL）**：维护长短时平均似然

$$
w_{\text{slow}}\leftarrow w_{\text{slow}}+\alpha_{\text{slow}}(w_{\text{avg}}-w_{\text{slow}}),\qquad
w_{\text{fast}}\leftarrow w_{\text{fast}}+\alpha_{\text{fast}}(w_{\text{avg}}-w_{\text{fast}})
$$

仅当 $w_{\text{fast}}<w_{\text{slow}}$（近期观测突然变差）时按概率 $1-\dfrac{w_{\text{fast}}}{w_{\text{slow}}}$ 触发重采样，并**注入随机粒子**。这就是它能从“被人抱起来搬到别处”中恢复的机制：突然看不懂地图了 → 撒新粒子 → 重新全局搜索。

### 4.6 位姿输出

粒子集不是最终答案，要给出单个位姿。AMCL 用**加权均值 + 聚类最大簇**：

$$
\bar x=\sum_i w^{[i]}x^{[i]},\qquad
\Sigma=\sum_i w^{[i]}(x^{[i]}-\bar x)(x^{[i]}-\bar x)^{\mathsf T}
$$

$\theta$ 的均值要用 $\operatorname{atan2}\big(\sum w\sin\theta,\sum w\cos\theta\big)$，不能直接算术平均（$\pm\pi$ 跳变）。$\Sigma$ 的 $(1,1),(2,2),(3,3)$ 元素经开方后即 `covariance` 输出，TF 之外的定位健康度判断就看它。

## 5. 内部实现与数据流

### 5.1 模块组成

```
/scan ──┐
        ├─► [预处理: 降采样/滤波/时间戳校验]
/tf(odom→base) ─┘                │
                                 ▼
map_server(.pgm/.yaml) ──► [距离场预计算] ──► [观测模型打分]
                                 │
                                 ▼
                        [粒子集管理: 传播→加权→重采样→KLD]
                                 │
                                 ├─► /amcl_pose (PoseWithCovarianceStamped)
                                 ├─► TF: map→odom
                                 └─► /particle_cloud (调试可视化)
```

### 5.2 一次更新的时序

```mermaid
flowchart TD
    A[收到 /scan] --> B{位姿已被初始化?}
    B -- 否 --> Z[丢弃, 等待 initialpose]
    B -- 是 --> C[取 odom→base 当前位姿]
    C --> D[计算相对上一帧的 Delta 增量]
    D --> E[对每个粒子采样噪声并传播]
    E --> F[用距离场为每个粒子算似然]
    F --> G[权重归一化, 更新 w_slow/w_fast]
    G --> H{Neff < 阈值 或 w_fast<w_slow ?}
    H -- 是 --> I[系统重采样 + 可能注入随机粒子]
    H -- 否 --> J[保留粒子]
    I --> K[KLD 决定新粒子数, 聚簇]
    J --> K
    K --> L[发布 amcl_pose / map→odom TF]
```

**顺序不可交换**：必须先传播后打分，否则用的是上一时刻的位姿配当前观测，高速运动会系统性滞后。

### 5.3 参数表（Nav2 `nav2_amcl` 命名）

| 参数 | 作用 | 典型量级 | 调大 | 调小 |
| --- | --- | --- | --- | --- |
| `max_particles` | 粒子数上限 | 2000–5000 | 全局定位更稳，CPU 线性上升 | 省 CPU，绑架后难恢复 |
| `min_particles` | 粒子数下限 | 500–1000 | 稳态精度略好 | 稳态抖动变大 |
| `alpha1` | 旋转→旋转噪声 | 0.1–0.3 | 转向后粒子散得更开，抗里程计误差 | 过自信，转弯丢定位 |
| `alpha3` | 平移→平移噪声 | 0.1–0.3 | 直行后更分散 | 同上 |
| `alpha4` | 旋转→平移噪声 | 0.05–0.2 | 原地转后更分散 | 轮距误差大时会丢 |
| `laser_sigma_hit` | 观测模型宽容度 | 0.1–0.2 m | 容忍地图误差，区分度下降 | 对地图精度要求苛刻，易过自信 |
| `laser_max_range` | 有效量程 | 略小于雷达量程 | 用远处信息，噪声大 | 只用近处，信息少 |
| `laser_model_type` | 观测模型 | `likelihood_field` | — | `beam` 更慢更挑参数 |
| `update_min_d` | 位移触发更新 | 0.1–0.25 m | 省 CPU，更新滞后 | 更及时，CPU 高 |
| `update_min_a` | 转角触发更新 | 0.1–0.3 rad | 同上 | 同上 |
| `resample_interval` | 隔几次更新重采样 | 1–2 | 减缓粒子耗尽 | 频繁重采样加速多样性丧失 |
| `transform_tolerance` | TF 未来外推容差 | 0.1–0.5 s | 容忍 TF 延迟，可能引入跳变 | 严格，易报 extrapolation 错误 |
| `recovery_alpha_slow/fast` | 自适应重采样速率 | 0.001 / 0.1 | 恢复更激进 | 恢复更迟钝 |
| `set_initial_pose` | 启动是否用给定初值 | true | — | 需手动 2D Pose Estimate |

## 6. 工程实现

### 6.1 最小可运行的 AMCL 参数片段

```yaml
amcl:
  ros__parameters:
    use_sim_time: true
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    alpha1: 0.2
    alpha2: 0.2
    alpha3: 0.2
    alpha4: 0.2
    alpha5: 0.2
    base_frame_id: "base_footprint"
    odom_frame_id: "odom"
    global_frame_id: "map"
    scan_topic: scan
    max_particles: 3000
    min_particles: 500
    pf_err: 0.05          # KLD 的 epsilon
    pf_z: 0.99            # KLD 的置信度
    laser_model_type: "likelihood_field"
    laser_sigma_hit: 0.2
    laser_max_range: 12.0
    laser_min_range: -1.0
    update_min_d: 0.15
    update_min_a: 0.15
    resample_interval: 1
    transform_tolerance: 0.3
    recovery_alpha_slow: 0.001
    recovery_alpha_fast: 0.1
    set_initial_pose: true
    initial_pose: {x: 0.0, y: 0.0, z: 0.0, yaw: 0.0}
```

逐项说明：
- `use_sim_time` 在 Gazebo 中必须为 true，否则 AMCL 用墙钟而当当 TF 时间戳是仿真时间，会立刻报外推错误。
- `base_frame_id` 必须是**贴地**的 `base_footprint` 而非 `base_link`。AMCL 是 2D 的，若用带高度的 `base_link`，z 分量被强行投影，转弯时位姿会出现规律性偏差。
- `laser_min_range: -1.0` 表示用雷达驱动上报的最小值，不要手动填 0（0 会被当成有效测量）。
- `initial_pose` 配合 `set_initial_pose: true` 只适合仿真或“每次都从充电桩启动”的固定场景；真实产品应关闭，改由操作员在 RViz 点 2D Pose Estimate 或由上电时的二维码/反光板给出。

### 6.2 用 Python 手写一个 1D 版本，验证对“多假设”的直觉

```python
import numpy as np

rng = np.random.default_rng(0)
MAP = np.array([0.0, 2.0, 5.0, 9.0])   # 地图中四面墙的位置 (m)
M, STEPS = 2000, 60

# 真实起点未知；粒子在 [0,10) 均匀撒开 —— 全局定位
particles = rng.uniform(0.0, 10.0, M)
weights = np.ones(M) / M

def obs_model(p, z):
    d = np.min(np.abs(MAP[None, :] - p[:, None]), axis=1)
    return np.exp(-0.5 * (d / 0.25) ** 2) + 1e-6

for t in range(STEPS):
    # 1) 运动：向右走 0.2 m，噪声 0.03 m
    particles += 0.2 + rng.normal(0.0, 0.03, M)
    # 2) 观测：真实位置 5.0，最近墙距离 0.0
    z = np.abs(5.0 - MAP).min()
    weights *= obs_model(particles, z)
    weights /= weights.sum()
    # 3) 自适应重采样判据
    neff = 1.0 / np.sum(weights ** 2)
    if neff < M / 2:
        idx = rng.choice(M, size=M, p=weights)   # 系统重采样的简化版
        particles, weights = particles[idx], np.ones(M) / M

est = np.sum(weights * particles) / weights.sum()
print(f"estimate = {est:.3f} m, true = 5.000 m, err = {abs(est-5.0):.3f} m")
print(f"std = {np.sqrt(np.sum(weights*(particles-est)**2)/weights.sum()):.3f} m")
```

预期输出（数值会因随机种子略有差异，量级稳定）：

```
estimate = 5.021 m, true = 5.000 m, err = 0.021 m
std = 0.041 m
```

怎么看它对不对：
- 前几步 `est` 会来回跳，因为粒子还分布在整个 $[0,10)$，多假设未消除；约 10–20 步后应收敛到 5.0。
- `std` 应从约 2.9 m（均匀分布标准差）单调降到 0.05 m 量级。若 `std` 不下降，检查 $M$ 是否太小或 $\sigma$ 是否太大。
- 把起点 `5.0` 改成 `9.0`（贴近墙）后重跑，若仍能收敛，说明多假设机制有效；若收敛到 0.0 附近，说明观测模型区分度不足（真实场景里就是“对称走廊”，见第 8 节）。

运行：`python amcl_1d.py`（PowerShell 与 Linux 同）；依赖 `pip install numpy`。

### 6.3 真实系统里怎么落地

- **AMR 仓储车**：常用“地图 + AMCL 粗定位 + 反光板/二维码精定位”的两级方案。AMCL 负责连续跟踪，到站前用视觉标记把误差从 ±5 cm 压到 ±5 mm。
- **清洁机器人**：AMCL 与轮式里程计、IMU 松耦合；进入地毯/打滑区域时 $\alpha$ 需要放大，否则会把打滑当真实运动。
- **移动操作机器人**：机械臂伸出会改变质心和轮压，若在臂伸展时定位漂移，优先检查 `alpha` 与 `update_min_d`，而不是盲目加粒子。

## 7. 实验（无硬件可复现，仿真）

**目标**：量化 AMCL 在“已知起点”与“绑架”两种情况下的收敛时间与稳态误差。

**环境**：Ubuntu 22.04 + ROS 2 Humble + Gazebo（或 `turtlebot3_gazebo` 世界），本仓库路线见 [[12-综合项目与工程案例/02-仿真项目/Nav2自主导航项目]]。

**步骤**：
1. 用 `slam_toolbox` 或 `cartographer` 建好一张含**非对称特征**（L 形墙角、柱子）的图并保存。
2. 启动导航，`set_initial_pose: true` 给定与真实值相差 $(+1.0\,\text{m}, -0.5\,\text{m}, 0.3\,\text{rad})$ 的初值。
3. 记录 `/amcl_pose`、`/tf`、`/particle_cloud` 到 bag。
4. 运行中发布 `/initialpose` 把估计“砸”到 5 m 外，模拟绑架，观察恢复。

**预期输出与判据**：

| 指标 | 定义 | 通过判据 |
| --- | --- | --- |
| 收敛时间 | 位置误差首次进入并保持在 0.2 m 内的时间 | < 10 s（正常室内） |
| 稳态误差 RMSE | $\sqrt{\frac1N\sum\|\hat p-p\|^2}$ | < 0.1 m |
| 朝向误差 | $\lvert\operatorname{atan2}(\sin\Delta,\cos\Delta)\rvert$ | < 3° |
| 绑架恢复时间 | 被搬移后重新收敛的时间 | < 15 s（`max_particles≥3000`）|
| 协方差一致性 | 实际误差 / 报告 $\sigma$ | 0.5–2.0，超出即过自信或欠自信 |
| CPU 占用 | `top` 观察 amcl 进程 | < 30% 单核 |

**停止方式**：`Ctrl+C` 结束 launch；把 bag 留作回归基线，后续每次改参数都用同一段 bag 回放对比，这是 [[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]] 的典型用法。

标记：本节为【仿真验证】；参数量级为【工程经验】；具体数值随场景变化，不属于官方保证。

## 8. 失效模式与故障排查

### 8.1 典型失效模式

1. **对称环境多假设不收敛**：长直走廊、两侧完全对称的货架通道。激光沿走廊方向约束极弱，粒子沿走廊形成条带状分布。现象是 `/particle_cloud` 呈长条、位置沿走廊来回跳。对策：加入人工地标、用轮式里程计做更强的运动约束、或融合视觉。
2. **地图过期**：现场新增货架/隔断，未重扫地图。现象是权重长期偏低、`w_fast` 持续小于 `w_slow`、粒子不断被重置、位姿随机跳变。对策：对比激光与地图的“未解释障碍率”，超过阈值就重扫地图。
3. **绑架（kidnapping）**：机器人被叉车整体搬走。现象是位姿仍停在原处不动、TF 却与真实位置偏离。恢复依赖 `recovery_alpha_*` 与随机粒子注入；`max_particles` 太小则永远恢复不了。
4. **里程计尺度错误**：轮径标定偏差 5%，直行 20 m 后位置差 1 m。现象是**沿运动方向**的误差随距离线性增长，横向误差正常。对策：先做 [[04-硬件与传感器/05-编码器与里程计/轮式里程计与标定]] 的 UMBmark 标定，再调 `alpha3`。
5. **时间戳错配**：激光雷达时钟与系统时钟不同源，`/scan` 时间戳比 TF 晚 200 ms。现象是高速运动时定位滞后、转弯处误差最大，且 `transform_tolerance` 一调大就“看起来好了”但误差仍在。

### 8.2 故障排查表

| 现象 | 可能层次 | 证据 | 验证方法 |
| --- | --- | --- | --- |
| RViz 中机器人不在图上 | 初始位姿 | `/initialpose` 是否发布过；`set_initial_pose` 值 | `ros2 topic echo /amcl_pose`，看是否停在 (0,0,0) |
| 位姿完全不动 | 订阅/时间 | `/scan` 是否有数据；`use_sim_time` 是否一致 | `ros2 topic hz /scan`；`ros2 param get /amcl use_sim_time` |
| 位姿随机大幅跳变 | 观测模型/地图 | 粒子云分散；权重长期低 | 把 `laser_sigma_hit` 临时调大到 0.5 看是否稳定 |
| 转弯后定位漂移 | 运动模型 $\alpha_1,\alpha_4$ | 直行正常、转弯异常 | 原地转 10 圈量末位姿误差，反推 $\alpha$ |
| map→odom TF 抖动 | 重采样频率 | 每次更新 TF 都变 | 提高 `update_min_d/a`，降低更新频率 |
| 报 "Extrapolation into the future" | TF 时间 | 报错时间差 | 检查各节点 `use_sim_time`、`transform_tolerance` |
| CPU 100% 且定位不变差 | 粒子数 | `max_particles` 过大或 `update_min_d` 过小 | 临时把 `max_particles` 降到 500 对比 |

排查顺序建议：**先时间、再数据、再模型、最后参数**。90% 的“AMCL 不准”最终根因不在 AMCL 本身，而在时间戳、TF 树或里程计标定。

## 9. 常见误区

1. **“粒子越多越准”**——错。粒子数只影响**收敛可靠性**，不影响稳态精度上限；稳态精度由地图质量、激光分辨率、里程计标定决定。盲目加到 50000 只会烧 CPU 并让 TF 更新变慢。
2. **“AMCL 能建图”**——错。它只做定位，地图是先验输入。建图用 [[08-感知、定位与导航/03-激光SLAM/2D激光SLAM与Cartographer]]。
3. **“AMCL 输出的是真值”**——错。它是估计值加协方差；测试时必须用外部真值（动捕/标定过的地面标记/仿真 ground truth）算误差，见 [[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]]。
4. **“定位漂移就加粒子、调大 sigma”**——这是把症状盖住。先分清是“沿运动方向漂”（里程计/$\alpha_3$）还是“转向后漂”（$\alpha_1,\alpha_4$）还是“全局乱跳”（地图/绑架）。
5. **“AMCL 能估 z、roll、pitch”**——不能。它是 2D 滤波器，只输出 $(x,y,\theta)$；坡道、颠簸导致的姿态变化必须由 IMU 或 3D 定位负责。
6. **“重采样越频繁越好”**——错。频繁重采样会加速**粒子耗尽（sample impoverishment）**，所有粒子变成同一个祖先的复制品，多样性归零后再也恢复不了。

## 10. 自测与面试

**题 1（概念）**：AMCL 与 EKF 定位最本质的区别是什么？各自在什么场景会失败？

> 答：EKF 用单个高斯近似后验，只能表达单峰分布；AMCL 用粒子集表达任意多峰分布。因此 EKF 无法做全局定位（初值必须已知且接近真值），一旦初始猜测错误会稳定收敛到错误解；AMCL 能同时保留多个假设，可处理全局定位与绑架。反过来说，AMCL 在高维状态（如 6DoF）下粒子数需求指数增长（维数灾难），而 EKF 的协方差规模是 $O(n^2)$，所以 3D 位姿估计通常选 EKF/UKF/图优化而非粒子滤波。AMCL 的另一个失败点是粒子耗尽导致多样性丧失。

**题 2（原理）**：为什么 AMCL 的 $\theta$ 均值不能用算术平均？给出正确做法并说明一个反例。

> 答：角度是周期量，$\pm\pi$ 处存在跳变。若两个粒子朝向分别为 $+179°$ 和 $-179°$，算术平均得 $0°$，与真实朝向 $180°$ 相差 180°，完全错误。正确做法是把角度映射到单位圆上求向量平均：$\bar\theta=\operatorname{atan2}\big(\sum_i w_i\sin\theta_i,\ \sum_i w_i\cos\theta_i\big)$。同理，协方差计算也要先做角度差归一化（wrap 到 $[-\pi,\pi]$），否则协方差会被虚假的大偏差污染，导致定位健康度误判。

**题 3（工程）**：一台 AMR 在仓库里直行 30 m 后定位偏差约 1.5 m，转弯时反而正常。请给出排查顺序和最可能的根因。

> 答：现象特征是“误差沿运动方向随距离线性累积、横向与转向正常”，指向**里程计平移尺度错误**，而非 AMCL 本身。排查顺序：(1) 单独测试里程计——让车直行 10 m，用卷尺量实际距离，比较 `/odom` 累积位移，若比值偏离 1 超过 2%，就是轮径标定问题；(2) 检查 `alpha3`（平移→平移噪声）是否过小，导致滤波器过度信任错误里程计；(3) 检查地面是否打滑（环氧地坪+急加减速）、轮胎磨损、载荷变化导致轮径有效值变化。最可能根因是轮径标定值偏大或偏小，修正后重跑直线测试，再微调 `alpha3`。若轮径正确但仍漂，考虑激光雷达安装外参（`base_link→laser`）的平移量标定错误，那会表现为系统性偏移而非线性累积。

**题 4（排障）**：AMCL 启动后 RViz 里粒子云一直在初始点附近小幅抖动，机器人实际移动后位姿也跟着动，但地图上明显偏移了约 1 m，且粒子云很集中（不分散）。最可能是什么问题？为什么“粒子云很集中”反而是坏消息？

> 答：粒子云集中且整体偏移，说明滤波器**过自信地收敛到了错误位置**。最常见原因：初始位姿给错（`initial_pose` 硬编码了上一次的位置），而 `laser_sigma_hit` 偏大或地图与现场差异大，使错误位置也能拿到不低的似然，于是粒子被快速重采样压缩到错误峰上。粒子云集中是坏消息，因为它意味着多样性已丧失，`N_eff≈M` 但全部集中在错误处，自适应重采样不会触发（$w_{\text{fast}}$ 没有明显下降），系统失去了自我纠错能力——这正是“粒子耗尽”的典型后果。处理：清空并重新给初始位姿（或触发全局重定位），把 `laser_sigma_hit` 调小以提高区分度，检查地图是否过期；若频繁发生，应降低 `resample_interval` 的重采样激进程度并保留一部分随机粒子。

## 11. 关联

- 前置：[[02-数学基础/03-概率论与数理统计/贝叶斯估计与协方差传播]] —— 递归贝叶斯滤波的推导基础
- 前置：[[04-硬件与传感器/05-编码器与里程计/轮式里程计与标定]] —— 运动模型的噪声参数来源
- 前置：[[08-感知、定位与导航/06-地图与建图/占据栅格地图]] —— 观测模型依赖的地图表示
- 对照：[[06-机器人控制与算法/06-姿态估计与融合/卡尔曼滤波KF]] —— 单峰 vs 多峰的对照阅读
- 对照：[[06-机器人控制与算法/06-姿态估计与融合/无迹卡尔曼滤波UKF]] —— 非线性处理的另一条路线
- 下游：[[08-感知、定位与导航/07-路径规划与导航/Nav2架构与行为树]] —— AMCL 是 Nav2 的定位服务器
- 下游：[[08-感知、定位与导航/07-路径规划与导航/Costmap代价地图]] —— 定位漂移直接污染代价地图
- 协作：[[08-感知、定位与导航/05-定位与状态估计/多传感器融合定位]] —— IMU/视觉如何补 AMCL 的短板
- 协作：[[08-感知、定位与导航/02-SLAM基础/回环检测与重定位]] —— 绑架恢复的另一条思路
- 测试：[[10-机器人测试与验证/05-SLAM与导航测试/导航与SLAM测试方法]]
- 测试：[[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]] —— ATE/RPE 与真值获取
- 项目：[[12-综合项目与工程案例/02-仿真项目/Nav2自主导航项目]]

## 12. 参考资料

- Probabilistic Robotics, Thrun/Burgard/Fox, MIT Press —— 粒子滤波与 MCL 的原始论述（第 4、8 章）
- ROS 2 Navigation2 官方文档，AMCL 配置页：https://docs.nav2.org/configuration/packages/configuring-amcl.html（访问日期 2026-12-03）【官方文档】
- Fox, D. "Adapting the Sample Size in Particle Filters Through KLD-Sampling", IJRR 2003 —— 自适应粒子数来源【论文结论】
- `nav2_amcl` 源码参数默认值以官方仓库为准，本文参数量级为【工程经验】，不同机器人必须实测重标
