---
type: algorithm
domain: 08-感知、定位与导航
level: intermediate
status: active
updated: 2026-12-03
---

# 位姿图优化与 g2o（Pose Graph Optimization, PGO）

> 把"一串带漂移的位姿 + 一堆相对观测"变成一个自洽的最小二乘问题，用稀疏求解器一次算平。

## 1. 为什么需要它
里程计是**递推**的：第 $k$ 步位姿 = 第 $k-1$ 步位姿 ⊗ 一步增量。每一步的微小误差被一路累乘，走 100 m 回起点，里程计会说"还差 1.2 m、偏了 8°"——这就是**漂移（drift）**。它无法自愈，因为递推里没有"我来过这里"的信息。

SLAM 的破局点是**回环（loop closure）**：识别出"当前帧 = 第 30 帧附近"，得到约束"$x_{100}$ 与 $x_{30}$ 的相对位姿是 $z$"。这条约束与里程计链**矛盾**（因为漂了）。位姿图优化要做的，就是在所有位姿都可微调的前提下，让全部约束的加权残差平方和最小。
- 只有前端：地图越走越歪，回环处出现"双层墙""鬼影"。
- 只做局部平均：改一个位姿，链条就断，地图撕裂。
- 在线滤波（EKF-SLAM）：协方差 $O(n^2)$，1 万个位姿就是 $10^8$ 个数，跑不动。

与相似技术的区别：**因子图/BA（Bundle Adjustment）**同时优化位姿和地图点，维数高一个量级；**位姿图**把地图点边缘化掉，只留位姿，因此能处理上万节点。2D 激光与视觉 SLAM 的后端几乎都用它。

## 2. 前置知识与边界
- 前置：[[02-数学基础/02-线性代数/旋转与齐次变换]]（齐次变换与复合）、[[02-数学基础/04-数值计算与优化/最小二乘与正规方程]]（残差平方和）、[[02-数学基础/04-数值计算与优化/非线性优化与高斯牛顿法]]（GN/LM）、[[02-数学基础/02-线性代数/李群与李代数SE3]]（流形上的加法）。
- 依赖：[[000-for_job/02-机器人/08-感知、定位与导航/02-SLAM基础/SLAM工程原理]]（后端在系统中的位置）、[[08-感知、定位与导航/02-SLAM基础/SLAM前端与数据关联]]（边从哪来）。
- 适用：位姿数 $10^2\sim10^6$、约束为相对位姿、误差可用马氏距离刻画。
- 不适用：需同时优化三维点（用 BA）；观测是纯绝对量（普通最小二乘即可）；无回环且只在线递推（滤波更省算力）。

## 3. 直观理解
想象一张**弹簧网**：每个位姿是一个可移动的小球，每条约束是一根弹簧，自然长度就是测量 $z_{ij}$，软硬由信息矩阵 $\Omega_{ij}$ 决定（协方差小 = 硬）。里程计边是短而硬的弹簧，连成链；回环边是一根长弹簧，把链尾拉回链头。初始时链尾在错误位置，长弹簧被拉得很长、弹力很大；放开所有小球找势能最低点，整条链被**均匀分摊**形变——不会只改链尾，而是全链微微弯曲。
关键直觉：**优化不是"改回环那一帧"，而是"让全图分摊误差"**。所以回环后必须全局重优化，不能局部修补。

## 4. 原理与数学
### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $x_i=(\mathbf{t}_i,\theta_i)$ | 第 $i$ 个位姿，$\mathbf{t}\in\mathbb{R}^2,\theta\in\mathbb{R}$ | m, rad |
| $T_i\in SE(2)$ | $x_i$ 对应的齐次变换，$3\times3$ | — |
| $z_{ij}$ | 边 $(i,j)$ 的测量相对位姿 | m, rad |
| $\Omega_{ij}$ | 信息矩阵 $3\times3$，$\Omega=\Sigma^{-1}$ | m$^{-2}$, rad$^{-2}$ |
| $e_{ij}$ | 该边残差，$3\times1$ | m, rad |
| $J_{ij}$ | 残差对 $x_i,x_j$ 的雅可比，$3\times6$ | 无量纲 |
| $H,\mathbf{b}$ | 正规方程的系数矩阵与右端项 | — |

### 4.2 误差函数（为什么这样定义）

$$
e_{ij}=t_2v\!\left(Z_{ij}^{-1}\,T_i^{-1}T_j\right),\qquad Z_{ij}=v_2t(z_{ij})
$$

- $T_i^{-1}T_j$：把 $j$ 变换到 $i$ 的坐标系，是 $SE(2)$ 元素。
- 左乘 $Z_{ij}^{-1}$：把真值再变换到"测量坐标系"里，等价于问"若信测量，真值该补多少"。好处是**误差为零当且仅当 $T_i^{-1}T_j=Z_{ij}$**，且误差落在局部切空间，可直接线性化。
- $t_2v(\cdot)$：矩阵变回 $(\Delta x,\Delta y,\Delta\theta)$，$\Delta\theta=\mathrm{atan2}(R_{10},R_{00})$。
- 角度必须归一化到 $(-\pi,\pi]$：否则 $359°$ 与 $-1°$ 被当成差 $360°$，权重放大上万倍，优化直接崩。

### 4.3 目标函数与高斯-牛顿

$$
F(\mathbf{x})=\sum_{(i,j)\in\mathcal{E}} e_{ij}^{\top}\Omega_{ij}e_{ij}
\ \Rightarrow\ \underbrace{\Big(\sum J_{ij}^{\top}\Omega_{ij}J_{ij}\Big)}_{H}\Delta\mathbf{x}
=-\underbrace{\sum J_{ij}^{\top}\Omega_{ij}e_{ij}}_{\mathbf{b}}
$$

$F$ 是**马氏距离平方**之和，不是欧氏距离：$\Omega$ 大的方向（测量可信）残差被罚得重，$\Omega=\Sigma^{-1}$（$\Sigma$ 来自前端匹配的 Hessian 或标定）。把 $e_{ij}(\mathbf{x}\boxplus\Delta\mathbf{x})\approx e_{ij}+J_{ij}\Delta\mathbf{x}$ 代入并对 $\Delta\mathbf{x}$ 求导置零即得右式，其中 $\boxplus$ 是流形加法（2D 直接加，3D 乘 $\exp(\delta^\wedge)$）。

$H$ **稀疏**：一条边只连两个节点，$J_{ij}$ 只有两个 $3\times3$ 非零块，贡献只落在 $(i,i),(i,j),(j,i),(j,j)$。$n=10^4$ 时 $H$ 是 $3\times10^4$ 阶，但每行只有约 7 个非零块。稠密 Cholesky 是 $O(N^3)$，$N=3\times10^4$ 需 $2.7\times10^{13}$ 次运算，不可能；稀疏 Cholesky（AMD 排序）在链 + 少量回环的图上接近 $O(N)$。**g2o 的核心价值就是这个稀疏求解器加图结构管理。**

**规范自由度（gauge freedom）**：$F$ 对整张图的刚体平移旋转不变，$H$ 奇异（2D 零空间 3 维）。必须固定一个节点（等价于加极强先验）或加阻尼 $\lambda I$，否则无唯一解，求解器报 `Indeterminate`。

### 4.4 鲁棒核（假阳性回环的解药）

$$
\rho(s)=\begin{cases}s & s\le\delta^2\\ 2\delta\sqrt{s}-\delta^2 & s>\delta^2\end{cases},\quad F=\sum\rho\!\left(e^{\top}\Omega e\right)
$$

Huber 核：残差小于 $\delta$ 时退化为二次（正常边），超出后线性增长（外点被降权）。$\delta$ 常取 $\sqrt{\chi^2_{3,0.95}}\approx2.8$。没有核函数，一条错回环（残差 $10^4$）会压过几十条正确里程计边，把整张图拉歪。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A[前端: 里程计边] --> C[图构建]
    B[回环检测: 回环边] --> C
    C --> D[初始化: 里程计链位姿]
    D --> E[线性化: 逐边算 e 与 J]
    E --> F[累加 H, b 的稀疏块]
    F --> G[固定节点0 / 加阻尼]
    G --> H[稀疏 Cholesky 解 H·dx = -b]
    H --> I{chi2 变化 < 1e-6 或迭代 > 10?}
    I -- 否 --> E
    I -- 是 --> J[输出位姿 + 边缘协方差]
    J --> K[重建地图 / 更新 TF]
```

g2o 分三层：**core**（`SparseOptimizer`、`OptimizableGraph`、`OptimizationAlgorithm` 的 GN/LM/DogLeg）、**solver**（`BlockSolver` + `LinearSolverCSparse/Eigen/PCG` + `SparseBlockMatrix`）、**types**（`VertexSE2`、`EdgeSE2`、`RobustKernelHuber` 等）。

| 参数 | 作用 | 典型量级 | 调大/调小的影响 |
|---|---|---|---|
| 迭代上限 | 防死循环 | 10–30 | 大：慢但对病态图更稳；小：未收敛 |
| LM 阻尼 $\lambda$ | 步长信任域 | $10^{-4}\sim10^{2}$ | 大：退化为梯度下降；小：接近 GN，易发散 |
| 卡方阈值 | 外点判定 | 3 维取 7.8 | 大：放过错边；小：误杀正确边 |
| 信息矩阵 | 边的软硬 | 平移 $\sigma\approx0.05$ m | 填错量纲 → 病态 |
## 6. 工程实现
### 6.1 可运行 Python 版（2D PGO，纯 numpy）

输入：20 个位姿的正方形回路真值、加噪里程计边、一条回环边；输出迭代 chi2。判据：chi2 单调下降且优化后末端误差减半。

```python
import numpy as np
def v2t(v):
    c, s = np.cos(v[2]), np.sin(v[2])
    T = np.eye(3); T[0,0], T[0,1] = c, -s
    T[1,0], T[1,1] = s, c; T[0,2], T[1,2] = v[0], v[1]
    return T
def t2v(T):
    return np.array([T[0,2], T[1,2], np.arctan2(T[1,0], T[0,0])])
def wrap(a):
    return (a + np.pi) % (2*np.pi) - np.pi
def err(z, xi, xj):                       # 残差 = 测量逆 * (xi^-1 * xj)
    E = np.linalg.inv(v2t(z)) @ np.linalg.inv(v2t(xi)) @ v2t(xj)
    v = t2v(E); v[2] = wrap(v[2]); return v
def jac(z, xi, xj, eps=1e-6):             # 数值差分雅可比，省去手推 SE(2)
    e0 = err(z, xi, xj); Ji = np.zeros((3,3)); Jj = np.zeros((3,3))
    for k in range(3):
        d = np.zeros(3); d[k] = eps
        Ji[:,k] = (err(z, xi+d, xj) - e0) / eps
        Jj[:,k] = (err(z, xi, xj+d) - e0) / eps
    return Ji, Jj
rng = np.random.default_rng(0)            # 造真值: 正方形回路 20 步
gt = [np.array([0.0, 0.0, np.pi/2])]
for k in range(1, 20):
    dirs = [(0,1,0), (-1,0,np.pi/2), (0,-1,np.pi), (1,0,-np.pi/2)]
    dx, dy, dth = dirs[((k-1)//5) % 4]
    p = gt[-1].copy(); p[0] += dx*0.2; p[1] += dy*0.2; p[2] = wrap(p[2] + dth/5)
    gt.append(p)
edges = []
for k in range(19):                       # 里程计边: 真值 + 噪声
    rel = t2v(np.linalg.inv(v2t(gt[k])) @ v2t(gt[k+1]))
    rel[:2] += rng.normal(0, 0.01, 2); rel[2] = wrap(rel[2] + rng.normal(0, 0.005))
    edges.append((k, k+1, rel, np.diag([1/0.01**2, 1/0.01**2, 1/0.005**2])))
rel = t2v(np.linalg.inv(v2t(gt[19])) @ v2t(gt[0]))   # 回环边
edges.append((19, 0, rel, np.diag([1/0.05**2, 1/0.05**2, 1/0.02**2])))
x = np.zeros((20, 3))                     # 初值: 只积分里程计 = 漂移轨迹
for (i, j, z, _) in edges[:19]:
    x[j] = t2v(v2t(x[i]) @ v2t(z))
def chi2(x):
    return sum(err(z, x[i], x[j]) @ O @ err(z, x[i], x[j]) for (i,j,z,O) in edges)
print(f"init chi2 = {chi2(x):.3f}")
for it in range(10):                      # 高斯-牛顿
    H = np.zeros((60, 60)); b = np.zeros(60)
    for (i, j, z, O) in edges:
        e = err(z, x[i], x[j]); Ji, Jj = jac(z, x[i], x[j])
        H[3*i:3*i+3, 3*i:3*i+3] += Ji.T @ O @ Ji
        H[3*i:3*i+3, 3*j:3*j+3] += Ji.T @ O @ Jj
        H[3*j:3*j+3, 3*i:3*i+3] += Jj.T @ O @ Ji
        H[3*j:3*j+3, 3*j:3*j+3] += Jj.T @ O @ Jj
        b[3*i:3*i+3] += Ji.T @ O @ e; b[3*j:3*j+3] += Jj.T @ O @ e
    H[0:3, 0:3] += 1e8 * np.eye(3)        # 固定节点 0 = setFixed(true)
    dx = np.linalg.solve(H, -b)
    for k in range(20):
        x[k] += dx[3*k:3*k+3]; x[k, 2] = wrap(x[k, 2])
    print(f"iter {it}: chi2 = {chi2(x):.6f}")
print("末端误差:", np.linalg.norm(x[19][:2] - gt[19][:2]))
```
- `H[0:3,0:3] += 1e8*I` 就是 `vertex->setFixed(true)`；不加则矩阵奇异。
- 数值差分是为了避开手推 $SE(2)$ 的 $\mathcal{J}^{-1}$ 与伴随矩阵（3D 用 `Sophus` 的解析雅可比，快 5–10 倍且更准）。
运行：Windows `python pose_graph.py`；Linux `python3 pose_graph.py`。

### 6.2 g2o C++ 骨架（片段）

```cpp
g2o::SparseOptimizer opt;
auto* solver = new g2o::OptimizationAlgorithmLevenberg(
    std::make_unique<g2o::BlockSolver_6_3>(
        std::make_unique<g2o::LinearSolverCSparse<g2o::BlockSolver_6_3::PoseMatrixType>>()));
opt.setAlgorithm(solver);
for (int k = 0; k < n; ++k) {                     // 顶点
    auto* v = new g2o::VertexSE2();
    v->setId(k); v->setEstimate(poses[k]);
    if (k == 0) v->setFixed(true);                // 固定第一个
    opt.addVertex(v);
}
for (auto& m : measurements) {                    // 边
    auto* e = new g2o::EdgeSE2();
    e->setVertex(0, opt.vertex(m.i));
    e->setVertex(1, opt.vertex(m.j));
    e->setMeasurement(m.z);
    e->setInformation(m.info);                    // 3x3 信息矩阵
    e->setRobustKernel(new g2o::RobustKernelHuber());
    opt.addEdge(e);
}
opt.initializeOptimization();
opt.optimize(20);
```
`BlockSolver_6_3` 中 6 是 3D 位姿维数、3 是测量维数；2D 用 `BlockSolver_3_2`。选错会在尺寸断言处崩溃，是新手最常见的编译期错误。

## 7. 实验（无硬件可复现）
【仿真验证】目标：验证优化降低全局误差，且回环权重影响误差分摊方式。
1. 跑 6.1，记录 `init chi2` 与第 5 次迭代的 chi2（应降两到三个数量级）。
2. 回环边信息矩阵整体乘 100（更硬），重跑，看末端误差与中间节点位移量如何变化。
3. 注释掉 `H[0:3,0:3] += 1e8*I`，观察 `np.linalg.solve` 抛 `LinAlgError: singular`——规范自由度的直接证据。
4. 把回环测量偏 0.5 m（模拟假阳性）：不加核函数重跑，整图被拉歪；再加 Huber，影响被局部吸收。

成功判据：chi2 单调下降；末端误差 < 优化前一半；去掉固定节点必崩。停止方式 Ctrl+C，无副作用。
## 8. 测试与故障排查
| 指标 | 公式/定义 | 正常区间 | 说明 |
|---|---|---|---|
| 全局 chi2 | $\sum e^\top\Omega e$ | 与边数同量级 | 远大于边数 = 有系统性矛盾 |
| 单边残差 | $\sqrt{e^\top\Omega e}$ | $<3$ | $>7.8$ 应报警 |
| ATE | $\sqrt{\frac1n\sum\|\mathbf{t}_i-\hat{\mathbf{t}}_i\|^2}$ | 见 [[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]] | 需真值 |

| 现象 | 可能层次 | 证据 | 验证方法 |
|---|---|---|---|
| 报 `Indeterminate`/解发散 | 规范自由度未固定 | 无 fixed 顶点，$H$ 奇异 | 打印最小奇异值；固定 0 号顶点 |
| chi2 不降反升 | 雅可比符号错/角度未 wrap | 角度残差 $\approx\pm2\pi$ | 打印 $e$ 的角度分量 |
| 地图撕裂成两层 | 存在错误回环边 | 该边残差远大于其它边 | 按残差排序，加 Huber 或卡方剔除 |
| 位姿被拉向一侧且幅度巨大 | 信息矩阵量纲错 | $\Omega$ 元素量级差 $10^4$ | 检查对角是否含 $1/\sigma^2$ |

三个真实故障模式：
1. **数值雅可比步长过大**：$\varepsilon=10^{-3}$ 时角度差分截断误差让 $J$ 失真，chi2 停在 $10^{-1}$。改 $10^{-6}$ 或用中心差分即可。
2. **回环边顶点 id 写反**：误差变成 $Z^{-1}T_j^{-1}T_i$，"向前 1 m"被当成"向前 −1 m"，优化后轨迹镜像翻转。症状：chi2 收敛但地图完全对称错。
3. **多线程写 `H` 未加锁**：块累加丢失，同一 bag 重跑结果每次不同，且与单线程不一致。
## 9. 常见误区
1. **"PGO 能修掉所有误差"**：错。它只能在给定约束下找最优一致解；轮径标定错这类系统偏差会被分摊，不会消失。
2. **"信息矩阵填单位矩阵就行"**：错。平移 m 与旋转 rad 量纲不一致会让条件数爆掉，且丢失各边的相对可信度。
3. **"回环越多越好"**：错。一条假阳性回环足以毁掉全图，必须几何验证 + 鲁棒核。
## 10. 自测与面试
**Q1（概念）** 为什么位姿图的 $H$ 一定奇异？固定一个节点在数学上做了什么？
答：$F$ 对所有 $x_i\to Tx_i$（同一刚体变换 $T$）不变，因为残差只依赖 $T_i^{-1}T_j$，这构成至少 $d$ 维零空间（2D 为 3 维）。所以方程有无穷多解。固定 0 号顶点等价于把它的增量约束为零（在对应块加极大对角元或从方程中删去该块），消掉零空间得到唯一解。不要用"行列为零再置 1"的粗暴做法，那会破坏对称性。

**Q2（原理）** $\Omega$ 与 $\Sigma$ 什么关系？为什么用 $\Omega=\Sigma^{-1}$？
答：$\Omega=\Sigma^{-1}$。若直接用 $\Sigma$ 加权，噪声大的边反而权重更大，与"可信的边更硬"完全相反。用逆后 $e^\top\Sigma^{-1}e$ 是马氏距离平方，服从 $\chi^2$ 分布——这正是卡方外点检验的理论基础（3 维 7.815 对应 95%）。

**Q3（工程）** 5000 帧的 2D 激光 bag，回环后优化要 8 s，要求 < 1 s，怎么办？
答：① 确认用稀疏求解器（`LinearSolverCSparse`/`SimplicialLDLT`）而非稠密；② 换 AMD/COLAMD 排序减少 fill-in；③ 抽关键帧——位姿图不需要每帧一个节点，按 0.3 m/5° 抽，5000 帧可压到 800；④ 只优化受影响的子图，全图优化放到离线；⑤ 用 PCG 或增量式 iSAM2 避免全量重解。通常 ③+① 就够。

**Q4（排障）** 日志显示 chi2 从 $1.2\times10^3$ 收敛到 $9\times10^2$ 就停住，为什么？排查顺序？
答：chi2 远大于边数，说明存在**无法同时满足的约束**。顺序：① 按单边残差排序取 top-5，看是否集中在某段（那段有错回环或前端崩了）；② 看角度残差是否接近 $\pm\pi$（角度未 wrap 或顶点 id 反了）；③ 查 $\Omega$ 的量纲量级（某类边权重错 $10^4$ 倍）；④ 查是否同一条边加了两次（重复回环权重翻倍）；⑤ 以上都正常则考虑初值太差陷入局部极小，用 DogLeg 或先粗对齐再优化。
## 11. 关联
- 前置：[[02-数学基础/04-数值计算与优化/最小二乘与正规方程]]、[[02-数学基础/04-数值计算与优化/非线性优化与高斯牛顿法]]、[[02-数学基础/02-线性代数/李群与李代数SE3]]
- 上游：[[08-感知、定位与导航/02-SLAM基础/SLAM前端与数据关联]]（提供里程计边与匹配协方差）
- 下游：[[08-感知、定位与导航/02-SLAM基础/回环检测与重定位]]（回环边的来源）、[[08-感知、定位与导航/06-地图与建图/占据栅格地图]]（优化后重建地图）
- 协作：[[08-感知、定位与导航/03-激光SLAM/2D激光SLAM与Cartographer]]（同一套位姿图模型）、[[08-感知、定位与导航/01-机器人感知/点云配准ICP]]（匹配给出相对位姿与协方差）
- 测试：[[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]]、[[10-机器人测试与验证/05-SLAM与导航测试/导航与SLAM测试方法]]
- 跨模块：[[02-数学基础/02-线性代数/旋转与齐次变换]]、[[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]（优化结果经 TF 发布）
## 12. 参考资料
- Kümmerle R. 等，*g2o: A General Framework for Graph Optimization*，ICRA 2011；仓库 https://github.com/RainerKuemmerle/g2o （访问 2026-12-03）
- Grisetti G. 等，*A Tutorial on Graph-Based SLAM*，IEEE ITS Magazine 2010（误差函数与稀疏性推导的标准参考）
- 高翔，《视觉 SLAM 十四讲》第 6/10/11 讲（$SE(3)$ 雅可比与 g2o 用法）
