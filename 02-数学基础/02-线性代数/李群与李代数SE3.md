---
type: knowledge
domain: 02-数学基础
level: advanced
status: active
updated: 2026-12-03
---

# 李群与李代数 SE(3)（Lie Group and Lie Algebra）

> 位姿不是 6 个可以随便加减的普通数字：旋转矩阵之间有正交约束，四元数有范数约束。李群把“合法的位姿集合”描述成一个弯曲的曲面，李代数给出曲面在某个点处的切平面。于是“优化位姿”就变成反复“在切平面上走一步，再回到曲面上”——这是 g2o、Ceres、GTSAM 里所有位姿优化的底层机制。

## 1. 为什么需要它

**优化器只会做加法，而位姿不能直接加。** 位姿图的节点是 $T_i\in SE(3)$。如果直接对 12 个数做梯度下降，$R+\Delta R$ 一般不再是旋转矩阵（用一次就“散架”）。如果对四元数 4 个数优化，要额外维护 $\|q\|=1$ 的约束，数值上很难稳定。李代数给出一个**无约束的 6 维参数**（旋转 3 + 平移 3），可以像普通向量一样加减，再用指数映射“回卷”到合法的位姿上。

**误差函数需要在切空间里线性化。** 重投影误差、ICP 残差、IMU 预积分残差都是位姿的非线性函数。求导时我们需要问：“位姿往左/往右扰动一个极小量 $\delta\xi$，残差怎么变？”这个雅可比只在切空间里有定义，离开李群语言就写不出正确的公式。

**插值与外推需要“沿着曲面走”。** 两点位姿之间的插值，本质是在 $SE(3)$ 上走测地线；机械臂末端走直线时，姿态的连续变化也用它描述。见 [[02-数学基础/02-线性代数/四元数与旋转插值|四元数与旋转插值]]。

与四元数方案的对比：四元数用 4 个数（含 1 个约束）表示旋转，优点是无奇异、插值方便；李代数用 3 个数表示“旋转增量”，优点是无约束、可直接参与最小二乘；两者配合使用——**状态存四元数/矩阵，增量用李代数**，是工程上的标准做法。

## 2. 前置知识与边界

- 旋转矩阵与齐次变换：见 [[02-数学基础/02-线性代数/旋转与齐次变换|旋转与齐次变换]]；本笔记默认读者会算 $R^\top R=I$、$\det R=1$、$T=\begin{bmatrix}R&t\\0&1\end{bmatrix}$。
- 四元数与轴角、双覆盖：见 [[02-数学基础/02-线性代数/四元数与旋转插值|四元数与旋转插值]]，指数映射与轴角是同一个东西的两种写法。
- 矩阵指数、泰勒展开、雅可比：见 [[02-数学基础/01-高等数学/导数微分与泰勒线性化|导数微分与泰勒线性化]]。
- 最小二乘与高斯牛顿：见 [[02-数学基础/04-数值计算与优化/非线性优化与高斯牛顿法|非线性优化与高斯牛顿法]]，本笔记的“用途”一节直接对接它。

**适用范围**：$SO(3)$、$SE(3)$ 的群结构，$\mathfrak{so}(3)$、$\mathfrak{se}(3)$，hat/vee，指数/对数映射，伴随，左/右雅可比，左/右扰动模型，位姿优化中的用法。

**不适用范围**：一般李群理论（根系统、表示论）、$SIM(3)$ 与尺度、流形上的二阶优化、李群上的概率分布（SGal(3) 等）；这些属研究向内容，工程中极少直接用到。

## 3. 直观理解

**地球仪与地图。** 地球表面是弯曲的（流形），但在一个城市范围内可以摊平成一张平面地图（切空间）。在平面上走路用 $x,y$ 加法很方便；走远了要“投影回地球表面”（指数映射）。李群就是地球仪，李代数就是那本地方向的平面地图。

**“走一步再回家”。** 优化一个姿态 $R$ 的流程是：

1. 在当前点建立切平面（用当前 $R$ 构造左/右扰动）；
2. 在切平面上解一个普通的最小二乘，得到增量 $\delta\in\mathbb{R}^3$；
3. 用 $R\leftarrow R\exp(\hat\delta)$ 回到曲面上；
4. 重复。

整个过程中“优化变量”始终是 3 维向量，约束自动满足。

**为什么旋转只有 3 个自由度，而矩阵有 9 个数？** 因为正交约束 $R^\top R=I$ 提供 6 个方程（对称矩阵 9 个元素中 6 个独立），$9-6=3$。李代数正是把这 6 个约束“商掉”后剩下的那 3 维。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 | 备注 |
|---|---|---|---|
| $SO(3)$ | 三维旋转群 | — | $\{R\in\mathbb{R}^{3\times3}\mid R^\top R=I,\det R=1\}$ |
| $SE(3)$ | 三维刚体变换群 | — | $\{(R,t)\}$，$t$ 单位 m |
| $\mathfrak{so}(3)$ | 旋转的李代数 | rad | 3 维，元素是反对称矩阵 |
| $\mathfrak{se}(3)$ | 刚体变换的李代数 | rad, m | 6 维，元素是 $4\times4$ 矩阵 |
| $\hat{\cdot}$ (hat) | 向量→反对称矩阵 | — | $\mathbb{R}^3\to\mathfrak{so}(3)$ |
| $\vee$ (vee) | 反对称矩阵→向量 | — | 逆运算 |
| $\omega$ | 旋转向量（轴×角） | rad | $\|\omega\|=\theta$ |
| $\xi=(\rho,\phi)$ | 李代数坐标/twist | m, rad | 本文约定前 3 平移、后 3 旋转 |
| $\operatorname{Exp},\operatorname{Log}$ | 指数/对数映射 | — | 群↔代数 |
| $J_l,J_r$ | 左/右雅可比 | — | $3\times3$ |
| $\operatorname{Ad}_T$ | 伴随矩阵 | — | $6\times6$ |

**约定警告**：不同书对 $\xi$ 的分量顺序不同（Sola 用 $(\rho,\phi)$，部分教材用 $(\omega,v)$）。本文与代码统一为**前 3 平移、后 3 旋转**；用别人的库时必须先确认顺序，这是最常见的一类“结果全错但不报错”的 bug。

### 4.2 群与流形

**群**是带一个二元运算的集合，满足四条：封闭性（运算结果仍在集合内）、结合律、有单位元、每个元素有逆元。$SO(3)$ 对矩阵乘法成群：两个旋转矩阵相乘仍是旋转矩阵，单位元是 $I$，逆是 $R^\top$。

**流形**是“局部看起来像欧氏空间”的集合。$SO(3)$ 是 3 维流形：在任意一点附近，可以用 3 个参数（切空间的坐标）连续地描述它。$SE(3)$ 是 6 维流形。

**李群**是“群运算光滑”的流形——乘法与求逆都是可微的，因此可以在上面做微积分。$SO(3)$、$SE(3)$ 都是李群。

**李代数**是李群在单位元处的切空间，再配一个“李括号”运算。$\mathfrak{so}(3)$ 的括号就是叉积：$[\omega_1,\omega_2]=\omega_1\times\omega_2$。

### 4.3 hat 算子与 $\mathfrak{so}(3)$

$$
\hat{\omega}=\begin{bmatrix}0&-\omega_z&\omega_y\\ \omega_z&0&-\omega_x\\ -\omega_y&\omega_x&0\end{bmatrix},\qquad
\hat{\omega}\mathbf v=\omega\times\mathbf v
$$

- **含义**：把叉积“$\omega\times$”写成矩阵乘法，于是 $\dot{\mathbf p}=\omega\times\mathbf p$ 变成线性微分方程 $\dot{\mathbf p}=\hat\omega\mathbf p$。
- **维度**：$\hat\omega\in\mathbb{R}^{3\times3}$，反对称（$\hat\omega^\top=-\hat\omega$），因此只有 3 个独立元素。$\vee$ 是它的逆：$\hat\omega^\vee=\omega$。
- **性质**：$\hat\omega^2=\omega\omega^\top-\|\omega\|^2 I$；$\hat\omega^3=-\|\omega\|^2\hat\omega$。这两条是推导指数映射的关键。

$\mathfrak{se}(3)$ 的元素是 $4\times4$ 矩阵：

$$
\hat{\xi}=\begin{bmatrix}\hat{\phi}&\rho\\ 0&0\end{bmatrix},\qquad \xi=\begin{bmatrix}\rho\\\phi\end{bmatrix}\in\mathbb{R}^6
$$

其中 $\rho$ 是平移部分（m），$\phi$ 是旋转部分（rad）。$\hat{\xi}$ 是 $4\times4$ 矩阵。

### 4.4 指数映射：从代数回到群

**推导（$SO(3)$）**。解 $\dot R=\hat\omega R$、$R(0)=I$，得 $R(t)=e^{\hat\omega t}$。把 $\omega=\theta\mathbf u$（$\|\mathbf u\|=1$）代入泰勒级数，利用 $\hat{\mathbf u}^2=\mathbf u\mathbf u^\top-I$、$\hat{\mathbf u}^3=-\hat{\mathbf u}$，奇偶项分离：

$$
e^{\hat\omega}=\sum_{k=0}^\infty\frac{(\theta\hat{\mathbf u})^k}{k!}
=I+\Big(\theta-\frac{\theta^3}{3!}+\cdots\Big)\hat{\mathbf u}+\Big(\frac{\theta^2}{2!}-\frac{\theta^4}{4!}+\cdots\Big)\hat{\mathbf u}^2
$$

$$
\boxed{\;e^{\hat\omega}=I+\sin\theta\,\hat{\mathbf u}+(1-\cos\theta)\,\hat{\mathbf u}^2\;}
$$

即 $R=\cos\theta\,I+\sin\theta\,\hat{\mathbf u}+(1-\cos\theta)\mathbf u\mathbf u^\top$（罗德里格斯公式）。**成立条件**：$\theta=\|\omega\|$，$\mathbf u$ 单位；$\theta\to0$ 时退化为 $I+\hat\omega$。

**对数映射（反解）**：

$$
\theta=\arccos\frac{\operatorname{tr}R-1}{2},\qquad
\omega=\frac{\theta}{2\sin\theta}\big(R-R^\top\big)^\vee
$$

- $\operatorname{tr}R=1+2\cos\theta$ 给出 $\theta$；$R-R^\top=2\sin\theta\,\hat{\mathbf u}$ 给出轴。
- **奇异点**：$\theta=0$（$R=I$，$R-R^\top=0$，除零）与 $\theta=\pi$（$\sin\theta=0$，除零且轴符号不唯一）。
- 工程处理：$\theta<\varepsilon$ 时取 $\omega\approx\tfrac12(R-R^\top)^\vee$；$\theta$ 接近 $\pi$ 时改用 $R+I$ 的最大列提取轴（见第 6 节代码）。

**数值例子**（第 6 节实测）：$\omega=(0,0,0.5)$ 时 $R=\begin{bmatrix}0.877583&-0.479426&0\\0.479426&0.877583&0\\0&0&1\end{bmatrix}$，与解析的 $\cos0.5/\sin0.5$ 差 $0.0$；$\operatorname{Log}$ 回来得 $(0,0,0.5)$，误差 $0.0$。$\theta=\pi$ 时用特殊分支，误差 $8.9\times10^{-16}$。

**一阶近似**：$\|e^{\hat\omega}-(I+\hat\omega)\|$ 在 $\|\omega\|=0.1$ 时为 $6.5\times10^{-4}$，$0.01$ 时为 $6.5\times10^{-6}$，$0.001$ 时为 $6.5\times10^{-8}$——**误差按 $\theta^2$ 缩小**，这个二次关系说明一阶近似只在“小增量”时可用（优化里 $\delta$ 通常 $10^{-3}$ 量级，正好）。

### 4.5 $SE(3)$ 的指数映射

解 $\dot T=T\hat\xi$ 得 $T(t)=e^{\hat\xi t}$。展开后：

$$
e^{\hat\xi}=\begin{bmatrix}e^{\hat\phi}& V\rho\\ 0&1\end{bmatrix},\qquad
V=I+\frac{1-\cos\theta}{\theta^2}\hat\phi+\frac{\theta-\sin\theta}{\theta^3}\hat\phi^2
$$

- $V$ 叫左雅可比（下面 4.7），它把“李代数里的平移 $\rho$”映射成“群里的实际平移 $t$”。**为什么不是 $t=\rho$**：因为平移与旋转耦合——边转边走时，旋转会“带着”位移拐弯。
- **数值例子**：取 $\xi=(1,0,0,\,0.1,0.2,0.3)$，$e^{\hat\xi}$ 的平移部分是 $(0.978484,\;0.151568,\;-0.093874)$，**不是** $(1,0,0)$——旋转把平移“带偏”了约 $11°$ 的方向。而若 $\rho$ 恰好与 $\phi$ 平行（如 $\rho=(1,2,3)$、$\phi=(0.1,0.2,0.3)$），则 $\hat\phi\rho=0$，$V\rho=\rho$，平移原样保留。两条实测的 $\operatorname{Log}$ 往返误差分别为 $1.1\times10^{-16}$ 与 $5.6\times10^{-17}$。**这个对照说明 $V$ 只在“转轴与位移不平行”时才产生可见偏差**，也解释了为什么只用纯平移或单轴例子测试会漏掉 $V$ 的 bug。
- **纯平移** $\phi=0$ 时 $V=I$、$t=\rho$，往返误差 $0.0$——这是最容易验证的分支。

### 4.6 伴随：换参考系

$$
\operatorname{Ad}_T=\begin{bmatrix}R&\hat t R\\ 0&R\end{bmatrix}\in\mathbb{R}^{6\times6}
$$

它满足核心恒等式（第 6 节实测误差 $1.1\times10^{-16}$）：

$$
T\,e^{\hat\xi}\,T^{-1}=e^{\widehat{\operatorname{Ad}_T\xi}}
$$

**含义**：把“在 $A$ 坐标系下描述的旋量”换到 $B$ 坐标系，只需左乘 $\operatorname{Ad}_{T_{BA}}$。**用途**：传感器外参变换、把机体系速度换成世界系速度、协方差在不同坐标系间传递（$\Sigma'=\operatorname{Ad}_T\Sigma\operatorname{Ad}_T^\top$）。

**结构记忆**：左上、右下都是 $R$（旋转把两个三维分量各自转一下），右上 $\hat tR$ 是“平移引起的耦合”——平移会把旋转变成额外的平移分量，这正是“绕远处一点转”等价于“自转 + 公转”的代数表达。

### 4.7 左/右雅可比

$$
J_l(\phi)=I+\frac{1-\cos\theta}{\theta^2}\hat\phi+\frac{\theta-\sin\theta}{\theta^3}\hat\phi^2,\qquad
J_r(\phi)=J_l(-\phi)
$$

其中 $\theta=\|\phi\|$。它刻画“在切空间里加一个增量，经过指数映射后实际改变了多少”，是 $SE(3)$ 上求导的“链式修正因子”。$\theta\to0$ 时 $J_l\to I+\tfrac12\hat\phi$。

**数值验证**（第 6 节）：用 $\operatorname{Log}\big(e^{\hat\phi+h}e^{-\hat\phi}\big)/h$ 做数值差分，与解析 $J_l$ 的最大差 $1.9\times10^{-9}$（$h=10^{-7}$），说明公式与实现一致。

### 4.8 扰动模型：左乘还是右乘

给姿态加一个微小增量，有两种写法：

- **左扰动（世界系）**：$R\leftarrow\exp(\hat\delta)R$，增量在固定参考系里解释；
- **右扰动（机体系）**：$R\leftarrow R\exp(\hat\delta)$，增量在自身坐标系里解释。

两者都保持 $SO(3)$（实测正交性误差 $\sim10^{-16}$），但**数值不同**：$R_0=\operatorname{Exp}(0.2,0.3,-0.1)$、$\delta=(0.01,0,0)$ 时，左乘与右乘结果的最大元素差 $0.00303$，即约 $0.17°$。写成公式：

$$
\exp(\hat\delta)R=R\exp\big(\widehat{R^\top\delta}\big)
$$

**选择规则**：残差定义在哪个坐标系，就用哪个扰动。重投影误差（像素系）通常用左扰动；IMU 预积分残差（机体系）通常用右扰动。**同一次优化里混用左右扰动而不做转换，是最隐蔽的“不收敛”来源。**

## 5. 内部实现与数据流

位姿图优化的一次迭代：

```mermaid
flowchart TD
    A[当前位姿 T_i, 四元数存储] --> B[构造残差 r_ij]
    C[观测/约束 T_ij] --> B
    B --> D[对 delta_xi 求雅可比 J]
    D --> E[组装 H = J^T W J, b = J^T W r]
    E --> F[解 H delta = -b]
    F --> G[回卷 T_i <- T_i Exp(delta)]
    G --> H{收敛?}
    H -- 否 --> B
    H -- 是 --> I[输出位姿 + 协方差]
```

关键参数表：

| 参数 | 作用 | 典型量级 | 调大/调小的影响 |
|---|---|---|---|
| 收敛阈值 $\|\delta\|$ | 停止条件 | $10^{-6}$ | 放宽则精度不足，收紧则迭代次数暴增 |
| 扰动侧（左/右） | 雅可比一致性 | 固定一种 | 混用导致不收敛或收敛到错解 |
| $\theta$ 奇异阈值 | 对数映射分支 | $10^{-6}$ | 过大则小角度精度差，过小则 $\pi$ 附近爆 |
| LM 阻尼 $\lambda$ | 步长控制 | $10^{-4}\sim10^{2}$ | 见 [[02-数学基础/04-数值计算与优化/非线性优化与高斯牛顿法|非线性优化与高斯牛顿法]] |

## 6. 工程实现

```python
import numpy as np

def hat(w):
    return np.array([[0, -w[2], w[1]],
                     [w[2], 0, -w[0]],
                     [-w[1], w[0], 0]])

def vee(W):
    return np.array([W[2, 1], W[0, 2], W[1, 0]])

def exp_so3(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + hat(w)
    K = hat(w / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K

def log_so3(R):
    c = min(1.0, max(-1.0, (np.trace(R) - 1) / 2))
    th = np.arccos(c)
    if th < 1e-12:
        return np.zeros(3)
    if abs(np.pi - th) < 1e-6:                 # pi 附近：用 R+I 提取轴
        A = (R + np.eye(3)) / 2
        i = int(np.argmax(np.diag(A)))
        u = A[:, i] / np.sqrt(max(A[i, i], 1e-16))
        return th * u
    return th / (2 * np.sin(th)) * vee(R - R.T)

def left_jac_so3(w):
    th = np.linalg.norm(w)
    if th < 1e-8:
        return np.eye(3)
    K = hat(w / th)
    return np.eye(3) + (1 - np.cos(th)) / th * K + (1 - np.sin(th) / th) * K @ K

def exp_se3(xi):
    v, w = xi[:3], xi[3:]
    th = np.linalg.norm(w)
    R = exp_so3(w)
    if th < 1e-8:
        V = np.eye(3) + 0.5 * hat(w)
    else:
        K = hat(w / th)
        V = np.eye(3) + (1 - np.cos(th)) / th * K + (1 - np.sin(th) / th) * K @ K
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = V @ v
    return T

def log_se3(T):
    R, t = T[:3, :3], T[:3, 3]
    w = log_so3(R)
    th = np.linalg.norm(w)
    if th < 1e-8:
        V = np.eye(3) + 0.5 * hat(w)
    else:
        K = hat(w / th)
        V = np.eye(3) + (1 - np.cos(th)) / th * K + (1 - np.sin(th) / th) * K @ K
    return np.concatenate([np.linalg.solve(V, t), w])

def adjoint(T):
    R, t = T[:3, :3], T[:3, 3]
    Ad = np.zeros((6, 6))
    Ad[:3, :3] = R
    Ad[3:, 3:] = R
    Ad[:3, 3:] = hat(t) @ R
    return Ad
```

逐段要点：

1. `exp_so3` 用单位轴 $K$ 的形式，避免 $\theta^2$ 在分母上；$\theta<10^{-12}$ 走一阶分支，防止 $0/0$。
2. `log_so3` 的三处保护分别对应：$\theta=0$、$\theta=\pi$、一般情况。`np.argmax(np.diag(A))` 选最大对角元，避免除以接近 0 的数。
3. `exp_se3` 的 `V` 与 `left_jac_so3` 是同一个矩阵；代码重复但语义不同——一个用于平移映射，一个是雅可比。
4. `log_se3` 必须解 $V\rho=t$，**不能直接取 $\rho=t$**；$V$ 在 $\theta$ 大时明显偏离 $I$。
5. `adjoint` 的右上块是 `hat(t) @ R`，顺序不能反（$R\hat t\neq\hat tR$）。

实测输出（节选，脚本 `n18_se3.py`）：

```
hat(w)^T = -hat(w): True
exp(z*0.5) 与解析式差 = 0.0
log(R) = [0.  0.  0.5]  误差 = 0.0
pi 任意轴 log 误差 = 8.881784197001252e-16
|exp(w d) - (I + hat(w) d)| = 6.499e-04  d=0.1
|exp(w d) - (I + hat(w) d)| = 6.500e-06  d=0.01
log(exp(xi)) 误差 = 5.551115123125783e-17
max|T Exp(xi) T^-1 - Exp(Ad xi)| = 1.11e-16
左乘与右乘差 = 0.003032678182967208
左雅可比与数值差分 max 误差 = 1.93e-09
theta=3.141590  log 误差=1.345e-05  sin(theta)=2.654e-06
```

**如何判断输出正确**（五条判据）：

1. **hat 的反对称性**：`hat(w).T == -hat(w)`，且 `vee(hat(w))` 还原原向量。
2. **exp 与解析式一致**：绕单轴时与 $\cos/\sin$ 矩阵差 $0.0$，说明罗德里格斯实现正确。
3. **exp/log 往返**：一般点误差 $<10^{-15}$；纯平移误差 $0.0$。若纯旋转往返对、含平移往返错，就是 $V$ 或 $\rho$ 顺序的问题。
4. **伴随恒等式**：$<10^{-15}$。若差 $10^{-2}$，检查右上块是否为 $\hat tR$ 而不是 $R\hat t$。
5. **雅可比与差分**：$10^{-9}$ 量级符合中心/前向差分精度；若差 $10^{-2}$，检查 $J_l$ 里 $\hat\phi^2$ 的系数。

运行命令：Windows PowerShell `python n18_se3.py`；Linux `python3 n18_se3.py`。

**在真实系统中的落地**：

- 位姿图/BA：g2o 的 `VertexSE3Expmap`、Ceres 的 `LocalParameterization`（新版为 `Manifold`）都是“切空间加增量 + 回卷”，见 [[08-感知、定位与导航/02-SLAM基础/位姿图优化与g2o|位姿图优化与g2o]]。
- IMU 预积分：残差对旋转的雅可比要用右扰动，见 [[08-感知、定位与导航/05-定位与状态估计/IMU预积分|IMU预积分]]。
- 多传感器外参：$\operatorname{Ad}_T$ 用于把协方差从一个坐标系搬到另一个，见 [[08-感知、定位与导航/05-定位与状态估计/多传感器融合定位|多传感器融合定位]]。
- 运动学：机械臂雅可比本质是 $\mathfrak{se}(3)$ 坐标的线性映射，见 [[01-机器人基础理论/04-机器人运动学/雅可比矩阵与奇异位形|雅可比矩阵与奇异位形]]。

## 7. 实验（无硬件可复现）

**目标**：验证指数映射、伴随与左右扰动（【理论推导】+【仿真验证】）。

**步骤**：

1. 运行脚本，逐项对照第 6 节输出。
2. 把 `exp_se3` 的 $\xi$ 改成 $(0,0,0,0,0,\pi)$，检查 `log_se3` 是否仍能还原（$\pi$ 分支）；再把阈值从 $10^{-6}$ 改成 $10^{-12}$，重跑 $\theta=3.14159$ 那一行，记录误差从 $1.3\times10^{-5}$ 变成多少。
3. 构造 $T_1$ 与 $\xi$，验证 $T_1e^{\hat\xi}T_1^{-1}=e^{\operatorname{Ad}_{T_1}\xi}$；故意把 `Ad[:3,3:]` 改成 `R @ hat(t)`，看误差变成多少。
4. 用左扰动与右扰动分别算同一个残差的雅可比，数值差分对照，确认两者相差一个 $R$ 的旋转。

**预期输出**：$\pi$ 分支能还原（误差 $<10^{-15}$）；阈值过大时 $\theta\approx\pi$ 附近误差升到 $10^{-5}$；伴随写错时误差跳到 $10^{-2}$ 量级。

**成功判据**：能解释“为什么 $\theta=\pi$ 时轴符号不唯一，而 $\theta$ 仍唯一”；能说清左/右扰动的物理含义。

**停止方式**：脚本自然结束。**边界**：不涉及真实传感器与优化器，纯代数验证。

## 8. 测试与故障排查

| 指标 | 公式 | 正常区间 | 异常含义 |
|---|---|---|---|
| 正交性 | $\|R^\top R-I\|_F$ | $<10^{-9}$ | 未回卷或数值积分 |
| 行列式 | $\det R$ | $1\pm10^{-9}$ | 同上 |
| exp/log 往返 | $\|\operatorname{Log}(e^{\hat\xi})-\xi\|$ | $<10^{-12}$ | $V$ 或分量顺序错 |
| 伴随恒等式 | $\|Te^{\hat\xi}T^{-1}-e^{\operatorname{Ad}_T\xi}\|$ | $<10^{-12}$ | 伴随块顺序错 |
| 优化收敛 | $\|\delta\|$ 每步下降 | 单调、$<10^{-2}$ | 左右扰动混用 |

故障树（现象：位姿优化不收敛 / 结果整体偏移）：

- **层次 1 顺序**：$\xi$ 前 3 是旋转还是平移弄反。证据：纯平移测试失败、伴随恒等式失败。验证：用 $\xi=(0,0,0,0,0,0.1)$ 检查 $e^{\hat\xi}$ 是否只有旋转。
- **层次 2 单位**：角度用度、位移用米。证据：$e^{\hat\xi}$ 的旋转角是期望的 $57.3$ 倍。验证：打印 $\operatorname{Log}$ 的旋转部分模长。
- **层次 3 扰动侧**：残差用左扰动建模，雅可比按右扰动写。证据：迭代初期残差下降，后期震荡或发散布长被 LM 压到极小。验证：固定 $\delta$ 比较数值雅可比与解析雅可比，差值应是一个旋转矩阵。
- **层次 4 奇异点**：$\theta$ 接近 $\pi$ 时 `log` 出现 NaN。证据：日志里偶发 NaN，且发生在“转半圈”的位姿。验证：构造 $R=\operatorname{diag}(1,-1,-1)$ 测试。

三个真实故障模式：

1. **建图整体“拧”了一个角度**：里程计与激光的外参用了 $R\hat t$ 而不是 $\hat tR$，伴随矩阵错，回环闭合后整张图旋转偏移。证据：闭环误差随路径长度线性增长。修复：按 4.6 重写伴随并加单元测试。
2. **机械臂末端位姿偏差随距离增大**：把李代数平移 $\rho$ 当成实际平移 $t$，忽略了 $V$。证据：小角度时误差小、大角度时误差可达厘米级。修复：用 $V\rho$ 或直接对 $T$ 做复合。
3. **优化器迭代 100 次不收敛**：旋转部分用四元数 4 维变量但雅可比按 3 维写，维度不匹配被 numpy 广播“蒙对”，实际梯度错。证据：数值梯度与解析梯度差一个量级。修复：统一用 6 维增量 + `LocalParameterization`。

## 9. 常见误区

1. **“李代数就是旋转向量，直接相加即可。”** 错。$e^{\hat\xi_1}e^{\hat\xi_2}\neq e^{\widehat{\xi_1+\xi_2}}$（BCH 公式有交叉项），所以“两个旋转相加”只在增量极小时近似成立；工程上靠“小步 + 反复回卷”保证精度。
2. **“$\operatorname{Log}$ 总是唯一的。”** 错。$\theta=\pi$ 时轴 $\pm\mathbf u$ 给出同一个 $R$，对数映射不唯一；$\theta=0$ 时导数奇异。代码必须分支。
3. **“左扰动和右扰动只是符号差别。”** 错。它们对应不同参考系，数值差一个 $R$ 的旋转（实测 $0.17°$）；雅可比必须与残差定义匹配，否则优化会收敛到错解。
4. **“$SE(3)$ 的平移就是李代数里的平移。”** 错。二者差一个 $V$ 矩阵，大角度时差异显著。
5. **“李群优化一定比四元数优化好。”** 错。二者是同一件事的不同参数化；李群的优势是“无约束 + 6 维最小参数化”，代价是要实现 exp/log 及其雅可比。

## 10. 自测与面试

**题 1（概念）** 为什么 $SO(3)$ 是 3 维流形，而旋转矩阵有 9 个元素？
答：$3\times3$ 矩阵有 9 个元素；正交约束 $R^\top R=I$ 是对称矩阵等式，给出 6 个独立方程（对角 3 个 + 非对角 3 个），再加大 $\det R=1$ 排除镜像，剩 $9-6=3$ 个自由度。李代数正是这 3 维切空间的坐标。

**题 2（原理）** 证明 $e^{\hat\omega}=I+\sin\theta\hat{\mathbf u}+(1-\cos\theta)\hat{\mathbf u}^2$，并说明 $\theta\to0$ 时的极限。
答：把 $\hat\omega=\theta\hat{\mathbf u}$ 代入泰勒级数，用 $\hat{\mathbf u}^2=\mathbf u\mathbf u^\top-I$、$\hat{\mathbf u}^3=-\hat{\mathbf u}$ 把高次项折回 $\hat{\mathbf u}$ 与 $\hat{\mathbf u}^2$；奇次项系数和为 $\sin\theta$，偶次项（除 $I$）系数和为 $1-\cos\theta$。$\theta\to0$ 时 $\sin\theta\to\theta$、$1-\cos\theta\to\theta^2/2$，得 $I+\theta\hat{\mathbf u}+\tfrac{\theta^2}{2}\hat{\mathbf u}^2=I+\hat\omega+O(\theta^2)$，与一阶近似一致（实测 $\theta=0.001$ 时误差 $6.5\times10^{-8}$）。

**题 3（工程）** 位姿图优化中残差定义在机体系（$r=R_i^\top(t_j-t_i)-t_{ij}$），应该用左扰动还是右扰动？雅可比差什么？
答：右扰动，因为残差在机体系表达，扰动应作用在机体侧：$R_i\leftarrow R_i e^{\hat\delta}$。若误用左扰动，雅可比需要多乘一个 $R_i^\top$（把世界系增量转到机体系），否则梯度方向错，表现为“残差下降慢、后期震荡”。验证方法：数值差分对比，差值应恰为一个旋转。

**题 4（排障）** 优化日志显示前 5 次迭代残差从 1.0 降到 0.3，之后在 0.3 附近震荡不再下降。列出排查顺序。
答：先查雅可比与残差的扰动侧是否一致（数值差分对照，最有效）；再查是否在 $\theta\approx\pi$ 处 `log` 返回 NaN 或错轴（构造 $\pi$ 附近的位姿单测）；然后查信息矩阵权重是否量纲不一致（平移 m 与旋转 rad 混用导致条件数极差）；最后查 LM 阻尼是否过大（$\lambda$ 太大时步长趋零，看起来像“不下降”）。判据：解析与数值雅可比相对误差应 $<10^{-6}$。

## 11. 关联

- 前置：[[02-数学基础/02-线性代数/旋转与齐次变换|旋转与齐次变换]] — $SO(3)$/$SE(3)$ 的矩阵表示。
- 前置：[[02-数学基础/02-线性代数/四元数与旋转插值|四元数与旋转插值]] — 轴角、双覆盖、指数映射的另一种写法。
- 前置：[[02-数学基础/01-高等数学/导数微分与泰勒线性化|导数微分与泰勒线性化]] — 泰勒展开与雅可比。
- 前置：[[02-数学基础/02-线性代数/特征值与矩阵分解SVD|特征值与矩阵分解SVD]] — 正交矩阵与谱性质。
- 下游：[[02-数学基础/04-数值计算与优化/非线性优化与高斯牛顿法|非线性优化与高斯牛顿法]] — 用李代数做位姿优化的求解器。
- 应用：[[08-感知、定位与导航/02-SLAM基础/位姿图优化与g2o|位姿图优化与g2o]] — 节点/边与流形参数化。
- 应用：[[08-感知、定位与导航/05-定位与状态估计/IMU预积分|IMU预积分]] — 右扰动雅可比。
- 应用：[[08-感知、定位与导航/01-机器人感知/点云配准ICP|点云配准ICP]] — 迭代最近点的位姿更新。
- 测试：[[10-机器人测试与验证/00-机器人测试体系|机器人测试体系]] — 位姿数值库的单元测试。

## 12. 参考资料

1. Solà J., Deray J., Atchuthan D., *A Micro Lie Theory for State Estimation in Robotics*, arXiv:1812.01537（本笔记的约定与公式主要依据，待核实版本号）：https://arxiv.org/abs/1812.01537 （访问日期 2026-12-03）
2. Barfoot T., *State Estimation for Robotics*, Cambridge University Press（$SE(3)$ 指数映射与雅可比的系统推导，章节号待核实）。
3. g2o 文档, *VertexSE3Expmap*（流形上的位姿顶点实现）：https://github.com/RainerKuemmerle/g2o （访问日期 2026-12-03）
4. Ceres Solver 文档, *Manifold / LocalParameterization*：http://ceres-solver.org/nnls_modeling.html （访问日期 2026-12-03）

> 真实性标注：第 4.4–4.8、6、7 节数值由第 6 节脚本在 Python 3.15.2 + numpy 2.5.5 实机运行得到，属【仿真验证】；指数映射与伴随恒等式属【理论推导】；g2o/Ceres 的接口名称属【官方文档】；Barfoot 书章节号标“待核实”。
