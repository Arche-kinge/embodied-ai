---
type: algorithm
domain: 08-感知、定位与导航
level: advanced
status: active
updated: 2026-12-03
---

# 点云配准NDT（Normal Distributions Transform）

> NDT 把参考点云压成“一堆高斯分布”，再用概率得分衡量两帧的贴合程度；它比 ICP 更平滑、对初值更宽容，是 2D 激光定位与 3D 激光里程计的主流配准方法之一。

## 1. 为什么需要它

机器人每扫一帧点云，都要回答“我相对上一帧/地图移动了多少”。ICP 用最近点距离做目标函数，问题是：目标函数不连续（最近点会跳变）、依赖初值、在走廊等退化场景容易滑移。

NDT 的动机：把参考帧的离散点变成连续的概率密度场，查询点落在任何一个位置都能得到可微的得分，不需要逐点找最近邻。这样目标函数光滑、可以用牛顿法快速收敛，且体素化天然完成了降采样。

- 场景 A：2D 激光 AMR 在长走廊定位。ICP 的最近点关联在走廊方向无约束，容易沿墙滑；NDT 的体素高斯在墙面上形成连续势场，配合里程计初值可稳定收敛。
- 场景 B：3D 激光里程计帧间配准。NDT 先把目标帧体素化成几千个高斯，单次迭代代价远低于对十万点做 kNN。
- 没有它会怎样：只能用 ICP 或相关性扫描匹配（CSM），前者对初值敏感，后者在 3D 下计算量爆炸。

与 ICP 的区别：ICP 最小化点到点/点到面距离，NDT 最大化查询点在参考高斯混合模型下的似然；ICP 需要 KD 树近邻，NDT 只需查体素表。

## 2. 前置知识与边界

- 依赖 [[02-数学基础/03-概率论与数理统计/随机变量与高斯分布]]：多元高斯、协方差、马氏距离、对数似然。
- 依赖 [[02-数学基础/02-线性代数/特征值与矩阵分解SVD]]：协方差特征分解、正定性、求逆。
- 依赖 [[02-数学基础/01-高等数学/导数微分与泰勒线性化]]：梯度、海森矩阵、牛顿法二阶展开。
- 依赖 [[02-数学基础/02-线性代数/旋转与齐次变换]]：2D/3D 刚体变换、旋转矩阵参数化。
- 先读 [[08-感知、定位与导航/01-机器人感知/点云配准ICP]] 建立配准问题的共同框架。
- 不适用：NDT 假设每个体素内点服从单峰高斯，体素跨物体边界（墙面与地面交界）时分布多峰，精度下降；本文不涉及语义 NDT 与 GPU 实现。

## 3. 直观理解

想象把参考点云涂在一张“概率地图”上：每个小格子里点云的分布被画成一团椭圆云雾，中心是均值，椭圆形状是协方差。现在把待配准点云放上去，每个点落在云雾中心附近就得分高，落在边缘得分低。配准就是移动待配准点云，让所有点的总得分最大。

二维手算：某体素内 3 个点 $(0,0),(1,0),(0,1)$，均值 $(1/3,1/3)$。协方差

$$C=\frac{1}{3}\sum (p_i-\mu)(p_i-\mu)^\top=\begin{bmatrix}2/9&-1/18\\-1/18&2/9\end{bmatrix}$$

若查询点恰在均值处，马氏距离为 0，得分最高；查询点偏离时按 $C^{-1}$ 度量“偏离了几个标准差”。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $X=\{x_i\}$ | 参考点云（目标帧） | m |
| $Y=\{y_j\}$ | 待配准点云（源帧） | m |
| $V_k$ | 第 $k$ 个体素内的点集 | — |
| $\mu_k$ | 体素 $k$ 的均值 | m |
| $\Sigma_k$ | 体素 $k$ 的协方差，$3\times3$ 或 $2\times2$ | m² |
| $T(p)$ | 由参数 $p$ 决定的刚体变换 | — |
| $s(p)$ | 得分函数 | 无量纲 |
| $p$ | 参数向量，2D 为 $(t_x,t_y,\theta)$，3D 为 6 维 | m, rad |
| $H,g$ | 海森矩阵与梯度 | — |

### 4.2 体素化与高斯建模

把参考点云按边长 $l$ 分体素，对每个含点数 $|V_k|\ge n_{min}$ 的体素计算

$$\mu_k=\frac{1}{|V_k|}\sum_{x_i\in V_k}x_i,\qquad \Sigma_k=\frac{1}{|V_k|-1}\sum_{x_i\in V_k}(x_i-\mu_k)(x_i-\mu_k)^\top$$

逐符号：$l$ 是体素边长（2D 常用 1 m，3D 常用 1–2 m【工程经验】）；$n_{min}$ 常取 5–10，点太少的体素统计不可靠，直接丢弃。$\Sigma_k$ 必须正定，实际会加正则项 $\Sigma_k+\lambda I$（$\lambda$ 约 $10^{-3}$），并做特征值截断，防止退化体素（所有点共线）导致求逆爆炸。

参考帧的似然是高斯混合：

$$p(x)=\sum_k w_k\,\mathcal N(x;\mu_k,\Sigma_k),\qquad \mathcal N(x;\mu,\Sigma)=\frac{1}{\sqrt{(2\pi)^d|\Sigma|}}\exp\!\left(-\frac12(x-\mu)^\top\Sigma^{-1}(x-\mu)\right)$$

$w_k$ 是体素权重，最简单取 $1/N_V$（$N_V$ 为非空体素数）。工程实现通常不做归一化，直接对每个查询点取其所在体素的高斯得分，避免混合权重带来的远距离互斥问题。

### 4.3 得分函数

对源点 $y_j$ 施加变换 $T(p)$，得到 $y_j'=T(p)y_j$，其得分取所在体素 $k(j)$：

$$s(p)=\sum_j \exp\!\left(-\frac12\,(y_j'-\mu_{k})^\top\Sigma_{k}^{-1}(y_j'-\mu_{k})\right)$$

对数形式更常用，且与最大似然等价：

$$\ln s(p)=\sum_j -\frac12 (y_j'-\mu_k)^\top\Sigma_k^{-1}(y_j'-\mu_k)+\text{const}$$

物理意义：每个点贡献一个 $[0,1]$ 的“贴合度”，总得分是点云整体与参考分布的吻合度。得分越高越好，因此是最大化问题，牛顿步方向为 $H^{-1}g$（$g$ 为得分梯度）。

2D 变换：

$$T(t_x,t_y,\theta)=\begin{bmatrix}\cos\theta&-\sin\theta&t_x\\ \sin\theta&\cos\theta&t_y\\0&0&1\end{bmatrix}$$

### 4.4 梯度与海森

记 $q_j=y_j'-\mu_k$，残差 $r_j=q_j^\top\Sigma_k^{-1}q_j$，则单点得分 $f_j=e^{-r_j/2}$。对参数 $p$ 求导（链式法则）：

$$\frac{\partial f_j}{\partial p}=-f_j\,\Sigma_k^{-1}q_j\cdot\frac{\partial y_j'}{\partial p}$$

$$\frac{\partial^2 f_j}{\partial p^2}=f_j\left(\Sigma_k^{-1}q_j\frac{\partial y_j'}{\partial p}\right)^{\!\top}\!\left(\Sigma_k^{-1}q_j\frac{\partial y_j'}{\partial p}\right)-f_j\,\Sigma_k^{-1}\frac{\partial^2 y_j'}{\partial p^2}$$

实际实现常用高斯-牛顿近似：忽略二阶项与负号，用 $J^\top\Sigma^{-1}J$ 近似海森，其中 $J=\partial y_j'/\partial p$。这保证海森正定、迭代稳定，代价是收敛速度从二次降为近似二次。

2D 下 $y'=(x\cos\theta-y\sin\theta+t_x,\ x\sin\theta+y\cos\theta+t_y)$，于是

$$J=\frac{\partial y'}{\partial(t_x,t_y,\theta)}=\begin{bmatrix}1&0&-x\sin\theta-y\cos\theta\\0&1&x\cos\theta-y\sin\theta\end{bmatrix}$$

逐项：第一列是平移对 $x$ 的影响（单位 1），第三列是旋转的切向速度（量纲 m/rad）。这个矩阵正是 2D 变换的雅可比，与 [[06-机器人控制与算法/01-控制理论/状态空间与能控能观]] 中的线性化思路一致。

### 4.5 迭代步骤

1. 用当前位姿把源点变换到参考系。
2. 按体素查表，取 $\mu_k,\Sigma_k$，累加得分与梯度、海森。
3. 解 $H\Delta p=-g$（或 $H\Delta p=g$，取决于符号约定），得到增量。
4. 更新参数：2D 为 $t\leftarrow t+\Delta t,\ \theta\leftarrow\theta+\Delta\theta$；3D 需在李代数上更新 $T\leftarrow \exp(\Delta\xi^\wedge)T$，不能直接把欧拉角相加，否则大角度下不闭合。
5. 收敛判据：$|\Delta p|<\epsilon_p$ 或得分增量小于阈值，最多迭代 $N_{max}$（常 20–35 次）。

初值敏感性：NDT 的收敛域比 ICP 宽，但仍受体素尺寸约束。经验上初值误差应小于 1–2 个体素，否则会落入局部极大。工程上用轮式里程计、IMU 预积分或匀速模型给初值，并做多分辨率（粗体素先配准，再细化）。

## 5. 内部实现与数据流

```mermaid
flowchart TD
  A[参考点云] --> B[体素化 + 均值/协方差]
  B --> C[高斯体素表]
  D[源点云 + 初值 T0] --> E[变换到参考系]
  C --> F[查表计算得分/梯度/海森]
  E --> F
  F --> G{收敛?}
  G -- 否 --> H[解 H·dp = -g, 更新 T]
  H --> E
  G -- 是 --> I[输出 T 与得分/协方差]
```

关键参数表：

| 参数 | 作用 | 典型量级 | 调大/调小的影响 |
|---|---|---|---|
| 体素边长 $l$ | 分辨率与平滑度 | 2D 1.0 m，3D 1.0–2.0 m | 调大更平滑、精度降；调小易陷入局部极值 |
| 最小点数 $n_{min}$ | 体素有效性 | 5–10 | 调大丢失稀疏区约束 |
| 正则 $\lambda$ | 协方差正定 | $10^{-3}$ | 调大抑制退化体素、偏向各向同性 |
| 最大迭代 | 计算上限 | 20–35 | 调大可能过拟合噪声 |
| 收敛阈值 | 停止条件 | $10^{-3}$ m / $10^{-4}$ rad | 调小耗时增加、精度提升有限 |

## 6. 工程实现

下面实现完整 2D NDT：合成一个“房间”参考点云，把源点云用已知位姿变换后再加初值扰动，用数值微分计算梯度与海森做牛顿迭代，最后输出估计误差。

```python
# ndt2d_demo.py  Python 3.10+, 仅依赖 numpy
import numpy as np

rng = np.random.default_rng(7)

def make_room(n=4000):
    pts = []
    for _ in range(n):                      # 四面墙 + 一个箱子
        side = rng.integers(0, 4)
        if side == 0:   p = [rng.uniform(0, 10), 0.0]
        elif side == 1: p = [rng.uniform(0, 10), 8.0]
        elif side == 2: p = [0.0, rng.uniform(0, 8)]
        else:           p = [10.0, rng.uniform(0, 8)]
        pts.append([p[0] + rng.normal(0, 0.02), p[1] + rng.normal(0, 0.02)])
    box = np.column_stack([rng.uniform(3, 5, n // 4), rng.uniform(3, 5, n // 4)])
    return np.vstack([np.array(pts), box])

def transform(pts, tx, ty, th):
    c, s = np.cos(th), np.sin(th)
    R = np.array([[c, -s], [s, c]])
    return pts @ R.T + np.array([tx, ty])

class NDT2D:
    def __init__(self, cloud, res=1.0, min_pts=6):
        self.res = res
        keys = np.floor(cloud / res).astype(np.int64)
        self.cells = {}
        for k in map(tuple, keys):
            self.cells.setdefault(k, []).append(True)
        self.mu, self.inv = {}, {}
        for k in self.cells:
            m = (keys == np.array(k)).all(axis=1)
            v = cloud[m]
            if len(v) < min_pts:
                continue
            mu = v.mean(axis=0)
            C = np.cov(v.T) + 1e-3 * np.eye(2)   # 正则化保证正定
            self.mu[k] = mu
            self.inv[k] = np.linalg.inv(C)
    def score(self, src, p):
        pts = transform(src, *p)
        keys = np.floor(pts / self.res).astype(np.int64)
        s = 0.0
        for pt, k in zip(pts, map(tuple, keys)):
            if k not in self.mu:
                continue
            q = pt - self.mu[k]
            s += np.exp(-0.5 * q @ self.inv[k] @ q)
        return s

ref = make_room()
src = make_room(n=1500)
true_p = (0.35, -0.20, 0.03)          # 真值：源到参考的变换
src_moved = transform(src, *true_p)
ndt = NDT2D(ref, res=1.0, min_pts=6)

def num_grad_H(f, p, h=1e-4):
    g = np.zeros(3); H = np.zeros((3, 3))
    f0 = f(p)
    for i in range(3):
        e = np.zeros(3); e[i] = h
        g[i] = (f(p + e) - f(p - e)) / (2 * h)
        for j in range(3):
            ej = np.zeros(3); ej[j] = h
            H[i, j] = (f(p + e + ej) - f(p + e - ej)
                       - f(p - e + ej) + f(p - e - ej)) / (4 * h * h)
    return g, H

p = np.array([0.0, 0.0, 0.0])          # 初值：单位变换
for it in range(30):
    g, H = num_grad_H(lambda q: ndt.score(src_moved, q), p)
    try:
        dp = np.linalg.solve(H + 1e-6 * np.eye(3), -g)
    except np.linalg.LinAlgError:
        break
    p = p + dp
    if np.linalg.norm(dp) < 1e-5:
        break
# 逆变换：src = R(-θ)·(y - t)，不能直接把 -t 当平移
c, s = np.cos(-p[2]), np.sin(-p[2])
est = (src_moved - p[:2]) @ np.array([[c, -s], [s, c]]).T
err = np.mean(np.linalg.norm(est - src, axis=1))
print(f"iter={it+1} est=({p[0]:.4f},{p[1]:.4f},{p[2]:.4f})")
print(f"true=({true_p[0]:.4f},{true_p[1]:.4f},{true_p[2]:.4f})")
print(f"score={ndt.score(src_moved, p):.1f} mean_pt_err={err:.4f} m")
```

关键行：`NDT2D.__init__` 用体素键建立均值与协方差，`np.cov` 返回 $2\times2$，加 $\lambda I$ 后再求逆；`score` 对落不到任何体素的点直接跳过（等价于权重 0），这是标准做法；`num_grad_H` 用中心差分求梯度与海森，仅用于演示，生产代码应写解析雅可比；`est` 一行把估计变换的逆作用回源点，用来算物理误差。

正确性判据：`est` 应接近 `true_p`（误差约 $10^{-3}$ m 量级），`mean_pt_err` 应接近 0（合成数据无外点）；若迭代 30 次仍不收敛，说明初值超出收敛域或体素太小。把初值改成 `[2, 2, 0.3]` 再跑，应观察到错误收敛，这正是 4.5 节所说的初值敏感性。

运行：

```powershell
python ndt2d_demo.py
```

```bash
python3 ndt2d_demo.py
```

真实系统落地：PCL 提供 `pcl::NormalDistributionsTransform`，参数 `setResolution`、`setMaximumIterations`、`setTransformationEpsilon`、`setStepSize`；Autoware 的 `ndt_scan_matcher` 在其上做了多分辨率、初值预测与收敛判定。2D 场景常用 `ndt_2d`（如 `pointcloud_to_laserscan` 后的扫描配准）。3D 中位姿更新必须走 SE(3) 指数映射，不能把欧拉角直接相加。

## 7. 实验（无硬件可复现）

- 类型：【仿真验证】（合成点云 + 已知真值位姿）。
- 目标：测量收敛域与迭代次数随体素边长、初值偏差的变化。
- 步骤：固定种子，把初值依次设为 $(0,0,0)$、$(0.5,0.5,0.1)$、$(2,2,0.3)$；每次把 `res` 取 0.5/1.0/2.0 各跑一遍，记录迭代次数、位置误差、角度误差。
- 预期输出：初值 $0.5$ m 内、`res=1.0` 时约 8–15 次收敛，误差 $<0.01$ m；初值 2 m 时可能发散或收敛到错误极值；`res=0.5` 收敛域更小但精度更高。
- 成功判据：误差随初值偏差单调变差；粗体素迭代次数更少但终值误差更大，能解释这个权衡。
- 停止方式：脚本自然结束；若要加速，把 `num_grad_H` 换成解析雅可比，运行时间从数十秒降到亚秒级。

## 8. 测试与故障排查

指标：

| 指标 | 定义 | 正常参考 | 异常信号 |
|---|---|---|---|
| 配准残差 | 变换后源点到最近参考点平均距离 | 0.02–0.10 m | > 0.3 m 或持续上升 |
| 得分 | 4.3 节 $s(p)$ | 随场景规模变化 | 迭代中下降 |
| 迭代次数 | 到收敛的循环数 | 5–20 | 打满上限 |
| 协方差/信息矩阵 | 海森逆的对角 | — | 某方向方差极大=退化 |
| 位姿跳变 | 帧间估计与里程计之差 | < 0.1 m/帧 | 突变 > 0.5 m |

故障树：

1. 迭代不收敛、得分震荡 → 初值/步长层 → 打印每轮 $\Delta p$ 与得分 → 若 $\Delta p$ 符号反复，说明海森非正定或步长过大，加阻尼（Levenberg-Marquardt）或减小步长。
2. 走廊场景沿墙滑动 → 退化层 → 检查海森最小特征值 → 特征值接近 0 说明该方向无约束，需要融合里程计/IMU 或使用点到面约束补强。
3. 配准结果整体偏移一个体素 → 体素化层 → 检查 $l$ 与点云边界 → 大 $l$ 带来量化偏差，改小 $l$ 或多分辨率细化。
4. 动态物体导致偶发跳变 → 数据层 → 对比剔除动态点前后的得分 → 先用 [[08-感知、定位与导航/01-机器人感知/点云滤波与地面分割]] 去地面与聚类，再配准。

三个真实故障模式：
- 3D 中用欧拉角累加更新位姿：大角度旋转后变换不闭合，配准漂移，必须用 SE(3) 更新。
- 体素内点共线（栏杆、电线）：协方差奇异，求逆产生巨大数值，表现为得分 NaN；需特征值截断与正则化。
- 参考点云含大量地面点：地面在平坦场景提供不了水平约束，还稀释墙体权重，导致平面内漂移；先做地面分割可显著改善。

## 9. 常见误区

1. “NDT 不需要初值”。NDT 收敛域比 ICP 宽但有限，通常要求初值误差在 1–2 个体素内。
2. “体素越小精度越高”。小体素使高斯更尖、目标函数更崎岖，反而更容易陷入局部极值，且计算量上升。
3. “得分可以直接跨场景比较”。得分随点数、体素数量、场景尺度变化，只能用于同一场景内的收敛判断。
4. “NDT 一定比 ICP 快”。点少时 ICP 加 KD 树可能更快；NDT 的优势在点数大、需要平滑目标函数时。
5. “3D 位姿可以直接加欧拉角”。旋转不是向量，必须在流形上更新，否则误差累积且不满足正交约束。

## 10. 自测与面试

**题 1（概念）**：NDT 与 ICP 的目标函数本质区别是什么？各自对初值敏感的原因？
答：ICP 最小化“点到最近点/面的距离和”，关联关系（最近邻）随位姿变化而离散跳变，目标函数不连续、非凸，因此对初值敏感。NDT 最大化“查询点在参考高斯混合下的似然”，参考侧被连续化为概率场，目标函数关于位姿可微且较平滑，收敛域更宽；但仍受体素尺度限制，因为高斯只覆盖体素局部，初值过远会落到低似然区。

**题 2（原理）**：为什么 NDT 的协方差要加正则项 $\lambda I$？不加会怎样？
答：体素内点可能共线（墙面、栏杆）或过少，样本协方差接近奇异，行列式接近 0，高斯密度在垂直方向趋于无穷、求逆数值爆炸。加 $\lambda I$ 把所有方向的最小方差抬到 $\lambda$，保证正定与可逆，等价于假设“即使观测不到，也存在各向同性的先验不确定性”。$\lambda$ 过大会让分布趋于球形、丢失几何方向信息。

**题 3（工程）**：3D NDT 单帧配准耗时 200 ms，要求 50 ms，如何优化？
答：①体素表预计算并缓存参考帧（地图不变时只算一次），在线只做查表；②降采样源点云到 1–2 千点，得分函数对点数线性；③解析雅可比替代数值微分（数值微分要把得分算 6–12 次，解析只需 1 次）；④用多分辨率：粗层 2 m 体素少量迭代，细层 1 m 精修；⑤并行化点循环与 SIMD；⑥限制迭代上限并加早停。若仍不够，考虑 GPU 版 NDT 或换用点到面 ICP + 良好初值。

**题 4（排障）**：机器人在地下停车场长直通道中，NDT 配准的横向（垂直墙面方向）很准，沿通道方向漂移，如何解释与处理？
答：这是几何退化。通道两侧墙面在沿通道方向平移时点云几乎不变，得分函数在该方向平坦，海森最小特征值接近 0，估计方差极大。验证方法：对海森做特征分解，观察最小特征值及对应方向是否与通道平行；或人为给该方向加扰动看得分变化。处理：融合轮式里程计/IMU 提供该方向约束，引入先验信息矩阵做加权，或使用额外几何（地面标线、立柱）与多帧累积；工程上还要监控退化方向方差并对上层告警。

## 11. 关联

- 前置：[[08-感知、定位与导航/01-机器人感知/点云配准ICP]]（同一问题的距离度量版本，便于对比）
- 前置：[[02-数学基础/03-概率论与数理统计/随机变量与高斯分布]]、[[02-数学基础/01-高等数学/导数微分与泰勒线性化]]
- 前置：[[02-数学基础/02-线性代数/旋转与齐次变换]]
- 前置：[[08-感知、定位与导航/01-机器人感知/点云滤波与地面分割]]（配准前的必要清洗）
- 下游：[[08-感知、定位与导航/03-激光SLAM/3D激光SLAM与LOAM]]（帧间配准是里程计前端）
- 下游：[[08-感知、定位与导航/02-SLAM基础/位姿图优化与g2o]]（配准输出作为图的边）
- 协作：[[08-感知、定位与导航/03-激光SLAM/2D激光SLAM与Cartographer]]（扫描匹配的另一条技术路线）
- 测试：[[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]]

## 12. 参考资料

- Biber & Strasser, *The Normal Distributions Transform: A New Approach to Laser Scan Matching*, IROS 2003, https://ieeexplore.ieee.org/document/1249285（访问 2026-12-03）
- Magnusson et al., *The Three-Dimensional Normal-Distributions Transform — an Efficient Representation for Registration, Surface Analysis, and Loop Detection*, 2009（3D NDT 原始论文，访问 2026-12-03）
- PCL `NormalDistributionsTransform` 文档，https://pointclouds.org/documentation/（访问 2026-12-03）
- Autoware `ndt_scan_matcher` 文档（多分辨率与初值策略，具体版本以官方文档为准），https://autowarefoundation.github.io/autoware_universe/（访问 2026-12-03）
- 待核实：不同体素尺寸下的实测精度与耗时，强依赖场景与点数，本文数值为工程经验区间。
