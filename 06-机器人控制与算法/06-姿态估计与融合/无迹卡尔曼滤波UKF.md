---
type: algorithm
domain: 06-机器人控制与算法
level: intermediate
status: active
updated: 2026-12-03
---

# 无迹卡尔曼滤波（Unscented Kalman Filter, UKF）

> 不线性化函数，而是**挑一组确定性的采样点**去“试探”非线性函数，用这些点变换后的统计量（均值、协方差）代替雅可比近似，从而在强非线性下仍然保持正确的均值和协方差。

## 1. 为什么需要它

[[06-机器人控制与算法/06-姿态估计与融合/扩展卡尔曼滤波EKF]] 的做法是：在当前估计点求雅可比，做一阶泰勒近似，再套线性 KF 公式。它有两个硬伤：

1. **雅可比可能不存在或极难写**：分段函数、含 `if` 的传感器模型、查表模型、神经网络观测模型都写不出解析雅可比；数值差分又要选步长、噪声大。
2. **一阶近似丢掉了曲率**：函数弯得厉害时，均值会被系统性偏移，协方差被低估或高估，滤波器变得“过度自信”，最后发散。

最能说明问题的是 $x\sim\mathcal N(0,1)$、$h(x)=x^2$：真实 $E[h]=1$、$\mathrm{Var}[h]=2$；EKF 在 $\mu=0$ 处 $h'(0)=0$，给出均值 0、方差 0——**它认为观测恒为 0 且毫无不确定性**；UKF 取 sigma 点 $\{0,-1,+1\}$，映射得 $\{0,1,1\}$，均值 1、方差 2，**精确**。这不是极端构造：距离观测、姿态四元数、IMU 比力旋转都带这种平方/三角非线性。

与 EKF 的定位差异：

| 维度 | EKF | UKF |
|---|---|---|
| 近似方式 | 一阶泰勒（线性化） | 统计线性化（UT 变换） |
| 精度 | 一阶 | 均值三阶、协方差二阶 |
| 需要雅可比 | 是 | **否**（只需能算 $f,h$） |
| 计算量 | 1 次函数 + 雅可比 | $2n+1$ 次函数 |
| 弱点 | 强非线性/不可导 | 维数高时点太多、协方差可能非正定 |

## 2. 前置知识与边界

**前置**：

- [[06-机器人控制与算法/06-姿态估计与融合/卡尔曼滤波KF]]（预测/更新结构与 $Q,R,K$ 的含义，本篇不再重复推导）
- [[06-机器人控制与算法/06-姿态估计与融合/扩展卡尔曼滤波EKF]]（对比基线，只链接不修改）
- [[02-数学基础/00-面向机器人的数学基础]]（协方差、Cholesky 分解、矩阵平方根）
- 高斯分布与矩：待建设：随机变量与高斯分布

**适用**：状态维数中等（$n\lesssim 15$）、非线性明显、函数可求值但难求导。

**不适用**：$n$ 很大（点数 $2n+1$ 爆炸，每步 $O(n^3)$ 的 Cholesky 也吃不消，例如 100 维地图）；多峰后验（应用粒子滤波）；需要严格保证协方差正定的安全关键场景（应加平方根 UKF）。

## 3. 直观理解

把“分布”想象成一团**云**。EKF 把云压成一个点，在点上量斜率，假设云按直线传播——云拐弯了它不知道。UT 则在云上**按协方差的形状撒 5 个（或 $2n+1$ 个）探子**，让每个探子真的走一遍非线性函数，再把落点重新统计成新的云；因为探子亲自经历了弯曲，落点的均值和散布自然带上了曲率信息。

**一维手算**：$x\sim\mathcal N(0,1)$，$h(x)=x^2$，取 $\alpha=1,\beta=2,\kappa=0$ 使 $\lambda=\alpha^2(n+\kappa)-n=0$：

- 权重：$W_0^{(m)}=\frac{\lambda}{n+\lambda}=0$，$W_i^{(m)}=\frac{1}{2(n+\lambda)}=0.5$（$i=1,2$）
- 缩放系数 $\sqrt{n+\lambda}=1$，$\sqrt P=1$
- sigma 点：$X_0=0$，$X_1=+1$，$X_2=-1$
- 映射后：$h(X_0)=0$，$h(X_1)=1$，$h(X_2)=1$
- 均值 $=0\times0+0.5\times1+0.5\times1=1$ ✓（真值 1）

若用 EKF，此例给出 0，误差 100%。**这就是 UT 的全部卖点。**

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $x\in\mathbb{R}^n$ | 状态向量 | — |
| $P\in\mathbb{R}^{n\times n}$ | 状态协方差（对称正定） | 状态单位² |
| $f(\cdot)$ | 非线性状态转移 | — |
| $h(\cdot)$ | 非线性观测函数 | — |
| $n$ | 状态维数 | — |
| $\alpha$ | sigma 点散布尺度（常取 $10^{-3}\sim1$） | — |
| $\beta$ | 先验分布知识（高斯取 2） | — |
| $\kappa$ | 次级尺度（常取 0 或 $3-n$） | — |
| $\lambda$ | $\alpha^2(n+\kappa)-n$ | — |
| $W_i^{(m)},W_i^{(c)}$ | 均值/协方差权重 | — |
| $\mathcal X_i$ | 第 $i$ 个 sigma 点 | — |
| $L$ | Cholesky 下三角，$LL^\top=P$ | — |

### 4.2 UT 变换（Unscented Transform）定义

给定 $\mu,P$，构造 $2n+1$ 个点：

$$\mathcal X_0=\mu,\qquad \mathcal X_{i}=\mu+\big(\sqrt{(n+\lambda)P}\big)_i,\qquad \mathcal X_{n+i}=\mu-\big(\sqrt{(n+\lambda)P}\big)_i \tag{1}$$

其中 $(\sqrt{\cdot})_i$ 表示矩阵平方根的第 $i$ **列**。实用上取 $L=\mathrm{chol}(P)$（下三角），第 $i$ 列就是 $L_{:,i}$，于是 $\sqrt{(n+\lambda)P}$ 的列 $=\sqrt{n+\lambda}\,L_{:,i}$。

权重：

$$W_0^{(m)}=\frac{\lambda}{n+\lambda},\quad W_0^{(c)}=\frac{\lambda}{n+\lambda}+1-\alpha^2+\beta,\quad W_i^{(m)}=W_i^{(c)}=\frac{1}{2(n+\lambda)} \tag{2}$$

**为什么权重这样取**：要求这组点和权重能精确复现 $\mu$ 与 $P$（一、二阶矩无偏）且对称。$\sum W_i^{(m)}=1$ 保证均值无偏，$\sum W_i^{(c)}(\mathcal X_i-\mu)(\cdots)^\top=P$ 保证协方差无偏，两条约束解出上式；$\beta$ 项只进 $W_0^{(c)}$，用来补偿四阶矩（高斯时 $\beta=2$ 让协方差对二次函数也准）。

变换结果：

$$\bar y=\sum_{i=0}^{2n}W_i^{(m)}\,g(\mathcal X_i),\qquad P_{yy}=\sum_{i=0}^{2n}W_i^{(c)}\big(g(\mathcal X_i)-\bar y\big)\big(g(\mathcal X_i)-\bar y\big)^\top \tag{3}$$

精度结论【论文结论】：对任意非线性函数，UT 的均值估计精确到三阶、协方差精确到二阶（泰勒意义），EKF 只有一阶。代价是 $2n+1$ 次函数求值。

### 4.3 sigma 点与权重的数值实例

取 $n=2$，$\mu=(1,\,2)^\top$，$P=\begin{pmatrix}0.5&0.1\\0.1&0.3\end{pmatrix}$，$\alpha=1,\beta=2,\kappa=0\Rightarrow\lambda=0$，$\sqrt{n+\lambda}=\sqrt2\approx1.4142$。Cholesky：

$$L=\begin{pmatrix}\sqrt{0.5}&0\\ 0.1/\sqrt{0.5}&\sqrt{0.3-0.02}\end{pmatrix}=\begin{pmatrix}0.7071&0\\ 0.1414&0.5292\end{pmatrix}$$

于是 $\sqrt2\,L_{:,1}=(1.0000,\,0.2000)^\top$，$\sqrt2\,L_{:,2}=(0,\,0.7485)^\top$。

| $i$ | $\mathcal X_i$ | $W_i^{(m)}$ | $W_i^{(c)}$ |
|---|---|---|---|
| 0 | $(1.0000,\ 2.0000)$ | 0 | 2 |
| 1 | $(2.0000,\ 2.2000)$ | 0.25 | 0.25 |
| 2 | $(1.0000,\ 2.7485)$ | 0.25 | 0.25 |
| 3 | $(0.0000,\ 1.8000)$ | 0.25 | 0.25 |
| 4 | $(1.0000,\ 1.2515)$ | 0.25 | 0.25 |

**手算校验**（用 $h(x)=(x_1^2,\ x_1x_2)$）：

- $h(\mathcal X_1)=(4.0,\,4.4)$，$h(\mathcal X_2)=(1.0,\,2.7485)$，$h(\mathcal X_3)=(0,\,0)$，$h(\mathcal X_4)=(1.0,\,1.2515)$
- 注意 $W_0^{(m)}=0$，中心点**不参与**均值
- 第一分量：$0.25\times(4.0+1.0+0+1.0)=1.5$。真值 $E[x_1^2]=\mu_1^2+P_{11}=1+0.5=1.5$ ✓
- 第二分量：$0.25\times(4.4+2.7485+0+1.2515)=2.1$。真值 $E[x_1x_2]=\mu_1\mu_2+P_{12}=2+0.1=2.1$ ✓

两点结论：① 均值对二次函数**精确**；② 权重之和必须为 1，若漏算中心点而 $W_0^{(m)}$ 又不为零，均值必偏——这是实现时最常见的错。注意 $\lambda=0$ 时 $W_0^{(c)}=2$ 是非负的；工程常取 $\alpha=10^{-3}$，此时 $\lambda\approx-n$，$W_0^{(m)}$ 变成很大的负数（$n=4$ 时约 $-10^6$），带来严重数值问题（见第 8 节）。**调试优先用 $\alpha=1$**。

### 4.4 完整 UKF 递推

**预测**：① 由 $(\hat x_{k-1},P_{k-1})$ 按 (1)(2) 生成 $\mathcal X_{i,k-1}$；② 传播 $\mathcal X_{i,k|k-1}=f(\mathcal X_{i,k-1})$；③ $\hat x_k^-=\sum_i W_i^{(m)}\mathcal X_{i,k|k-1}$；④ $P_k^-=\sum_i W_i^{(c)}(\mathcal X_{i}-\hat x^-)(\cdots)^\top+Q$。

**更新**（用 $(\hat x_k^-,P_k^-)$ **重新生成** sigma 点，不要复用，因为 $P^-$ 已变）：⑤ 重新生成 $\mathcal X_i$；⑥ 观测传播 $\mathcal Z_i=h(\mathcal X_i)$，$\hat z^-=\sum W_i^{(m)}\mathcal Z_i$；⑦ $S=\sum W_i^{(c)}(\mathcal Z_i-\hat z^-)(\cdots)^\top+R$；⑧ 互协方差 $P_{xz}=\sum W_i^{(c)}(\mathcal X_i-\hat x^-)(\mathcal Z_i-\hat z^-)^\top$；⑨ $K=P_{xz}S^{-1}$，$\hat x=\hat x^-+K(z-\hat z^-)$，$P=P^--KSK^\top$。

**与 KF 的关系**：把 $f,h$ 换成线性函数时，UT 给出的 $\bar y=A\mu$、$P_{yy}=APA^\top$ 与解析结果完全一致，此时 UKF **退化为 KF**。所以 UKF 是 KF 的严格推广，不是另一个体系。

**角度处理**：涉及 $\theta$ 的分量必须在“求差”和“加权平均”时做 $(-\pi,\pi]$ 归一化，否则 $-179^\circ$ 与 $+179^\circ$ 会被平均成 $0^\circ$。这是姿态 UKF 的第一号 bug 来源。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A[x, P] --> B[Cholesky<br/>L=chol P]
    B --> C[生成 2n+1 个 sigma 点]
    C --> D[f 逐点传播]
    D --> E[加权求均值/协方差<br/>+Q]
    E --> F[重新生成 sigma 点]
    F --> G[h 逐点映射]
    G --> H[S, Pxz]
    H --> I[K=Pxz S^-1]
    I --> J[更新 x, P]
    J --> A
```

**参数表**：

| 参数 | 作用 | 典型取值 | 调大 | 调小 |
|---|---|---|---|---|
| $\alpha$ | 点离均值多远 | $10^{-3}$（论文常用）或 $1$（数值友好） | 点更分散、捕捉全局 | 点挤在一起、高阶信息丢失 |
| $\beta$ | 四阶矩补偿 | 2（高斯） | 协方差偏大 | 协方差偏小 |
| $\kappa$ | 次级尺度 | 0 或 $3-n$ | 中心点权重增大 | 中心点权重可为负 |
| $Q$ | 过程噪声 | 按模型误差标定 | 更信观测 | 更平滑 |
| $R$ | 观测噪声 | 实测标定 | 抗野值 | 跟随快 |

## 6. 工程实现

4 维状态（位置+速度）、极坐标观测（距离+方位）的 UKF，含角度归一化。

```python
import numpy as np
rng = np.random.default_rng(1)
dt, N, n = 0.1, 200, 4
A = np.array([[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]], float)
Q = np.diag([1e-4, 1e-4, 1e-2, 1e-2])
R = np.diag([0.09, np.deg2rad(1.0) ** 2])
alpha, beta, kappa = 1.0, 2.0, 0.0
lam = alpha**2 * (n + kappa) - n
Wm = np.full(2 * n + 1, 0.5 / (n + lam))
Wc = Wm.copy()
Wm[0] = lam / (n + lam)
Wc[0] = lam / (n + lam) + (1 - alpha**2 + beta)
print("W0m, W0c, Wi =", round(Wm[0], 3), round(Wc[0], 3), round(Wm[1], 3))
def h(x):
    """极坐标观测：距离 + 方位角"""
    return np.array([np.hypot(x[0], x[1]), np.arctan2(x[1], x[0])])
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi
def sigma_points(x, P):
    L = np.linalg.cholesky(P)
    X = np.tile(x, (2 * n + 1, 1))
    s = np.sqrt(n + lam)
    for i in range(n):
        X[1 + i] = x + s * L[:, i]
        X[1 + n + i] = x - s * L[:, i]
    return X
def ut_mean_cov(Y):
    Ymean = Wm @ Y
    D = Y - Ymean
    return Ymean, (Wc[:, None] * D).T @ D
# ---------- 真值轨迹 ----------
xt = np.array([5.0, 3.0, -0.5, 0.2])
truth = []
for k in range(N):
    xt = A @ xt + np.array([0, 0, rng.normal(0, 0.1), rng.normal(0, 0.1)])
    truth.append(xt.copy())
truth = np.array(truth)
zs = [h(t) + np.array([rng.normal(0, 0.3), rng.normal(0, np.deg2rad(1.0))]) for t in truth]
# ---------- UKF ----------
x = np.array([4.0, 4.0, 0.0, 0.0])
P = np.diag([4.0, 4.0, 1.0, 1.0])
est = []
for k in range(N):
    X = sigma_points(x, P)                    # 预测
    Xp = (A @ X.T).T
    x, P = ut_mean_cov(Xp)
    P = P + Q
    X = sigma_points(x, P)                    # 更新（重新生成）
    Z = np.array([h(xi) for xi in X])
    zmean, _ = ut_mean_cov(Z)
    zmean[1] = np.arctan2(np.sum(Wm * np.sin(Z[:, 1])), np.sum(Wm * np.cos(Z[:, 1])))
    Dz = Z - zmean
    Dz[:, 1] = wrap(Dz[:, 1])
    S = (Wc[:, None] * Dz).T @ Dz + R
    Pxz = (Wc[:, None] * (X - x)).T @ Dz
    K = Pxz @ np.linalg.inv(S)
    y = zs[k] - zmean
    y[1] = wrap(y[1])
    x = x + K @ y
    P = P - K @ S @ K.T
    P = 0.5 * (P + P.T)                       # 强制对称，抑制数值漂移
    est.append(x.copy())
est = np.array(est)
rmse = np.sqrt(np.mean((est[:, :2] - truth[:, :2])**2, axis=0))
print(f"位置 RMSE = {rmse[0]:.3f}, {rmse[1]:.3f} m")
print(f"速度 RMSE = {np.sqrt(np.mean((est[:, 2:] - truth[:, 2:])**2, axis=0))}")
print("P 最小特征值 =", np.min(np.linalg.eigvalsh(P)))
```

**关键行解释**：`alpha=1.0` 而不是 1e-3，避免 $W_0^{(m)}$ 变成巨大负数，先让滤波器跑对；`ut_mean_cov` 用矩阵化写法 `(Wc[:,None]*D).T @ D`，等价于逐项求和但快得多；方位角在**求新息**（`y[1]=wrap(...)`）和**求均值**（$\sin/\cos$ 加权）两处都要处理；`P = 0.5*(P+P.T)` 是廉价但必要的保护。

**运行**：`python ukf_demo.py`（Windows PowerShell）/ `python3 ukf_demo.py`（Linux）。

**预期输出**：`W0m, W0c, Wi = 0.0 2.0 0.25`；位置 RMSE 约 0.2–0.6 m；`P` 最小特征值 > 0。**如何判断正确**：把观测模型换成线性的 `h(x)=x[:2]`，UKF 结果应与线性 KF 一致到 $10^{-12}$ 级，这是最强的一致性自检。

## 7. 实验（无硬件可复现）

**目标**：验证 UT 精度、UKF 与 EKF 的差异、数值稳定性边界。

1. **UT 校验**（【理论推导】+【仿真验证】）：用 4.3 的 $\mu,P$ 与 $h(x)=x_1^2$，手算均值 1.5，程序输出须一致到 $10^{-12}$。
2. **EKF 对比**（【仿真验证】）：同一 4D 例子用 EKF 实现（$h$ 的雅可比 $=\begin{pmatrix}x/r&y/r&0&0\\-y/r^2&x/r^2&0&0\end{pmatrix}$），对比 RMSE。判据：观测非线性越强（$r$ 越小、角度跨度越大），UKF 优势越明显；$r$ 很大时两者几乎相同。
3. **$\alpha$ 扫描**：$\alpha\in\{10^{-3},10^{-2},0.1,1\}$，记录 RMSE 与 $P$ 最小特征值。判据：$\alpha=10^{-3}$ 时可能出现 $P$ 非正定或数值崩溃；$\alpha=1$ 稳定。
4. **一致性**：20 次蒙特卡洛，统计 NEES 均值（期望 4）。判据：落在 $[3,5]$ 内视为一致。
5. **停止方式**：脚本有限步自停。

## 8. 测试与故障排查

**指标**：$P$ 最小特征值应恒 $>0$；NEES $=e^\top P^{-1}e$ 的均值应 $\approx n$；$\sum W^{(m)}$ 应为 1；sigma 点跨度应与 $3\sigma$ 同量级（远大于说明 $\alpha$ 或 $P$ 异常）。

**故障表**：

| 现象 | 可能层次 | 证据 | 验证方法 |
|---|---|---|---|
| 第一步就报 Cholesky 失败 | $P$ 非正定 | 特征值有负 | 检查上一步 $P=P-KSK^\top$；改 Joseph 或平方根 UKF |
| 估计被中心点“吸住”不动 | $\alpha=10^{-3}$ 且 $W_0$ 巨大 | 打印 $W_0$，量级 $10^6$ | 改 $\alpha=1$ 或 $\kappa=3-n$ |
| 角度在 $\pm180^\circ$ 附近来回跳 | 未归一化 | 新息绝对值 $>180^\circ$ | 在求差与求均值处加 wrap |
| 协方差单步下降、随后发散 | $S$ 病态或 $R$ 过小 | $\mathrm{cond}(S)$ 很大 | 增大 $R$、用 Cholesky 解 $K$ |
| 精度不如 EKF | 点数或 $\beta$ 用错 | 对比 NEES | 检查 $n$ 是状态维数而非观测维数 |
| 高维时算不动 | 复杂度 $O(n^3)$ + $2n+1$ 次 $f$ | 单步耗时随 $n$ 暴涨 | 降维，或用 EKF/误差状态 UKF |

## 9. 常见误区

1. **“UKF 一定比 EKF 准”**。只在非线性明显时成立；接近线性时两者等价，而 UKF 贵 $2n+1$ 倍。选型看非线性强度，不看时髦。
2. **“UKF 不需要模型，只采样就行”**。它仍假设高斯、仍需 $f,h$ 与 $Q,R$，只是免了雅可比；$Q,R$ 标不好一样发散。
3. **“sigma 点越多越好”**。点数由 $n$ 唯一决定（$2n+1$），不能随意加；加点是粒子滤波思路，权重语义会变。
4. **“$\alpha$ 取 $10^{-3}$ 是标准做法，照抄即可”**。那是为了让点贴近均值以适配强非线性；浮点精度下 $\lambda\approx-n$ 会让 $W_0$ 爆炸，工程上常取 $\alpha\in[10^{-3},1]$ 并实测。
5. **“协方差出现微小负特征值没关系”**。Cholesky 会直接抛异常，滤波器当场死掉；必须每步对称化，并优先考虑平方根 UKF。

## 10. 自测与面试

**题 1（概念）**：UKF 为什么不需要雅可比？它靠什么保证均值/协方差的正确性？
> **解析**：它不近似函数，而是近似**分布**：用 $2n+1$ 个确定性点精确匹配原分布的一、二阶矩，再让这些点真实通过 $f,h$，最后用加权统计重建输出矩。正确性来自权重约束 $\sum W^{(m)}=1$ 与 $\sum W^{(c)}DD^\top=P$，使 UT 对三阶以内的非线性均值无偏。雅可比被“多次函数求值”替代。

**题 2（原理）**：$n=4$，$\alpha=1,\beta=2,\kappa=0$，写出 $\lambda$、$W_0^{(m)}$、$W_0^{(c)}$、$W_i$，并说明 $\sum W^{(m)}$ 是否等于 1。
> **解析**：$\lambda=1^2(4+0)-4=0$；$W_0^{(m)}=0/(4+0)=0$；$W_0^{(c)}=0+(1-1+2)=2$；$W_i^{(m)}=W_i^{(c)}=\frac{1}{2(4+0)}=0.125$，共 8 个。校验：$0+8\times0.125=1$ ✓。注意 $W^{(c)}$ 之和 $=3\ne1$，这是允许的——协方差权重只需满足二阶矩匹配，不要求和为 1。

**题 3（工程）**：把 UKF 用在四元数姿态上，直接对 4 个分量做 sigma 点会出什么问题？
> **解析**：四元数有单位范数约束，4 维欧氏空间里的 sigma 点平均后不再归一化；且 $q$ 与 $-q$ 表示同一旋转，直接相减会得到错误新息。改法：用**误差状态**（3 维旋转向量）做 UKF，即误差状态 UKF（ESUKF/乘性 UKF）：扰动施加在 3 维切空间，更新后把误差注入四元数并重新归一化。这是 VIO/INS 的标准做法。

**题 4（排障）**：某 UKF 跑 30 秒后报 `LinAlgError: Matrix is not positive definite`。给出排查顺序。
> **解析**：① 打印每步 $P$ 的最小特征值与 $\mathrm{cond}(P)$，定位从哪一步开始坏；② 是否因浮点误差失去对称性（先加 `P=0.5*(P+P.T)`）；③ $R$ 是否过小导致 $S$ 病态（增益近奇异）；④ $\alpha$ 是否取 $10^{-3}$ 使 $W_0^{(c)}$ 负得很大，负权重会破坏正定性；⑤ 以上都排除则换平方根 UKF（传播 $L$ 而非 $P$，天然正定）。

## 11. 关联

- 前置：[[06-机器人控制与算法/06-姿态估计与融合/卡尔曼滤波KF]]（结构完全继承，只是 UT 替换线性化）
- 对比：[[06-机器人控制与算法/06-姿态估计与融合/扩展卡尔曼滤波EKF]]（一阶近似基线，本笔记不修改该篇）
- 下游：待建设：IMU预积分（误差状态与 UT 的结合）
- 协作：[[06-机器人控制与算法/06-姿态估计与融合/互补滤波与姿态解算]]（轻量替代方案，用于算力受限场景）
- 上游模块：[[06-机器人控制与算法/00-机器人控制与状态估计]]
- 数学前置：[[02-数学基础/00-面向机器人的数学基础]]（Cholesky、协方差、矩阵平方根）
- 测试：[[10-机器人测试与验证/00-机器人测试体系]]（NEES/一致性检验的测试框架）
- 跨模块：[[08-感知、定位与导航/00-感知定位导航系统]]（融合定位中的滤波器选型）

## 12. 参考资料

- Julier S. J., Uhlmann J. K. “Unscented Filtering and Nonlinear Estimation”, *Proceedings of the IEEE*, 92(3), 2004. UT 变换与精度阶数的原始结论。
- Wan E. A., van der Merwe R. “The Unscented Kalman Filter for Nonlinear Estimation”, *AS-SPCC*, 2000. $\alpha,\beta,\kappa$ 权重取法与 SC-UKF 的提出。
- Thrun S., Burgard W., Fox D. *Probabilistic Robotics*, MIT Press, 2005，第 3 章（高斯滤波框架）。访问日期 2026-12-03。
- 注：本笔记算例均为合成数据，权重数值可按第 4.3 节表格逐项复核【已确认】。
