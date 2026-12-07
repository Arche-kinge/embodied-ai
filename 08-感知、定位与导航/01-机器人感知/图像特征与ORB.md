---
type: algorithm
domain: 08-感知、定位与导航
level: intermediate
status: active
updated: 2026-12-03
---
# 图像特征与 ORB

> 把一张图压缩成几百个“位置 + 方向 + 256 位指纹”，使同一物体在旋转、缩放、光照变化后仍能被认出并配对。ORB（Oriented FAST and Rotated BRIEF）是这类方法里最快、最常用的工程选择。

## 1. 为什么需要它

机器人要回答“这一帧和上一帧是不是同一个地方”。逐像素比灰度在相机一动后就失效：位置、角度、大小、曝光全在变。特征点把可比性建立在**局部结构**上——角点在旋转缩放后仍可重复检测，周围纹理可编码成对亮度不敏感的二进制串。没有它：视觉里程计无法建立帧间对应，只能靠轮速计，转弯漂移迅速增大；回环检测没有候选，地图首尾接不上；手眼标定缺对应点；模板匹配在目标转 15° 时就失败。

与相似技术对比：Harris 只有点、没有描述子和尺度；SIFT 尺度旋转都稳，但描述子是 128 维浮点、匹配慢；ORB 用金字塔补尺度、用二进制串把匹配降到汉明距离，精度略低但快一到两个数量级。ORB 的定位是“够用且便宜”：VGA 图提取 500 点，ARM 上常是几毫秒到十几毫秒量级（随平台与参数变化，以实测为准【工程经验】）。

## 2. 前置知识与边界

- 像素、内参与金字塔：见 [[08-感知、定位与导航/01-机器人感知/相机模型与图像形成|相机模型]]，特征坐标要能变成归一化坐标；尺度不变性靠金字塔，层内参缩放错了会系统性错配。
- SVD 与最小二乘：见 [[02-数学基础/02-线性代数/特征值与矩阵分解SVD|SVD]]、[[02-数学基础/04-数值计算与优化/最小二乘与正规方程|最小二乘]]。
- 适用：纹理充足、光照中等、运动不过快的场景；单目/双目/RGB-D 帧间匹配。
- 不适用：白墙、强逆光、运动模糊、重复纹理（走廊灯、货架）、夜间低照度。这些应改用直接法、线特征或激光。

## 3. 直观理解

**角点 = 往两个方向移动窗口，内容都明显变化的位置。** 沿直边移动内容不变，白墙内部任何方向都不变。把“移动后的灰度差”一阶展开得到结构张量，两个特征值就量化了两个方向的变化强度。以 3×3 patch 为例：`40 40 40 / 40 40 40 / 200 200 200` 是“水平边”，只有垂直方向有梯度；把最右一列改成 200 变成“垂直边”；再把左下与右上角也改掉，两个方向才都有变化——那才是角点。第二个直觉：**描述子要“跟点不跟景”**。同一角点会转、会缩，采样模式必须随估计方向旋转、随层级缩放：先用灰度质心估主方向 $\theta$，再把 256 对固定采样点整体旋转 $\theta$ 后比较灰度。

## 4. 原理与数学

| 符号 | 含义 | 单位 |
|---|---|---|
| $I(u,v)$ | 灰度，$u$ 列 $v$ 行 | 0–255 |
| $M,\lambda_1,\lambda_2$ | 结构张量与特征值 | 灰度²/px² |
| $t$ | FAST 亮度阈值 | 灰度 |
| $\theta$ | 主方向 | rad |
| $d_H$ | 汉明距离 | bit |
| $w$ | RANSAC 内点率 | 无量纲 |

### 4.1 Harris 角点

$$
E(a,b)=\sum w\big[I(u+a,v+b)-I(u,v)\big]^2\approx[a\ b]\,M\begin{bmatrix}a\\ b\end{bmatrix},\quad
M=\sum w\begin{bmatrix}I_x^2 & I_xI_y\\ I_xI_y & I_y^2\end{bmatrix}.
$$

一阶泰勒 $I(u+a,v+b)\approx I+I_xa+I_yb$ 给出二次型。$M$ 对称半正定，$\lambda_1\ge\lambda_2\ge0$：$\lambda_2>\tau$ 是角点，$\lambda_1\gg\lambda_2\approx0$ 是边，都小是平坦区。工程上用 $R=\det M-k(\operatorname{tr}M)^2$，$R>0$ 且大为角点；$k$ 越大越保守。$M$ 量纲是灰度²/px²，阈值与对比度、分辨率强相关，**换分辨率必须重调**。

### 4.2 FAST-9

半径 3 的圆周取 16 点，判断是否有连续 9 点同时比中心亮 $t$ 以上或暗 $t$ 以上：

$$
\exists k:\ \forall j\in\{0,\dots,8\},\ I(p_{k+j})>I(p)+t\ \text{或}\ I(p_{k+j})<I(p)-t .
$$

只有加减比较，没有乘除，所以快；先测 1、9、5、13 四点能排除绝大多数非角点。FAST 没有尺度、方向和质量分，ORB 用金字塔、灰度质心、Harris 排序补齐。

### 4.3 尺度与方向

第 $l$ 层缩放 $1/s^l$（默认 $s=1.2$），跨层换算 $(u_0,v_0)=(u_ls^l,v_ls^l)$、$f^{(l)}=f/s^l$。要覆盖 2 倍尺度变化需 $1.2^{L-1}\ge2$，即 $L\ge5$；层数越多越慢、高层点越稀。方向由圆窗内灰度一阶矩给出：

$$
m_{10}=\sum uI,\quad m_{01}=\sum vI,\quad \theta=\arctan_2(m_{01},m_{10}).
$$

$\theta$ 是亮度重心相对几何中心的方向，只是近似旋转等变，但只有加减乘法。$\arctan_2$ 的参数顺序先 $y$ 后 $x$，写反会让所有描述子转 90°。

### 4.4 rBRIEF 与比率检验

在 31×31 patch 内取 $n=256$ 对固定点，比较 5×5 平滑后的灰度：

$$
d_j=\begin{cases}1,&\bar I(\mathbf a_j)<\bar I(\mathbf b_j)\\0,&\text{否则}\end{cases},\qquad
\mathbf a_j'=R(\theta)\mathbf a_j,\ \ \mathbf b_j'=R(\theta)\mathbf b_j .
$$

平滑抑制噪声导致的 bit 翻转，去掉它误匹配率明显上升。采样点必须落在 patch 内且旋转后在图像内，所以边缘 15–19 px 的点要丢（`edgeThreshold`）。256 bit 打包 32 字节，匹配用 $d_H=\sum_j[d_j\ne d'_j]$，异或加查表 popcount，比 128 维浮点快一到两个数量级。对 A 中每个描述子在 B 里找最近与次近，接受 $d_1<\rho d_2$（$\rho\approx0.7$–$0.85$）：独一无二的匹配 $d_1\ll d_2$，重复纹理处 $d_1\approx d_2$ 不可信。还要给 $d_1$ 设绝对上限（如 64 bit），否则全是垃圾时比率检验也会通过。

### 4.5 几何验证：RANSAC

比率检验只保证“描述子像”，不保证几何一致。用单应（平面）或基础矩阵（一般场景）检验：随机取 $s=4$ 对解 DLT 得 $H$，算重投影误差 $\|H\tilde p_i-\tilde q_i\|$，小于 1–3 px 记内点，重复 $N$ 次取内点最多者，再用全部内点重估。迭代次数

$$
N=\frac{\log(1-p)}{\log(1-w^{s})}.
$$

$w=0.3,s=4,p=0.99$ 时 $N\approx566$；$w=0.15$ 时 $N\approx6900$，实时性崩掉。所以**先用比率检验把 $w$ 抬上去，再让 RANSAC 收尾**，顺序不能反。

## 5. 内部实现与数据流

```mermaid
flowchart LR
  A[灰度图] --> B[金字塔] --> C[逐层 FAST-9] --> D[Harris 排序+网格均分]
  D --> E[灰度质心定方向] --> F[rBRIEF 256bit] --> G[汉明匹配+比率检验] --> H[RANSAC 单应] --> I[内点匹配对]
```

输入是 `uint8` 灰度图与层内参，输出是 `(u, v, θ, octave, score, descriptor[32])`，下游只用这五元组。参数（OpenCV 默认值【官方文档】）：`nfeatures=500` 越大越稳但越慢；`scaleFactor=1.2`、`nlevels=8` 控制尺度覆盖；`edgeThreshold=31` 决定边缘剔除；`patchSize=31`；`fastThreshold=20` 越大点越少越强。

## 6. 工程实现

下面只用 numpy 走完整链路：合成块状纹理 → 旋转+平移生成第二帧 → FAST-9 + 网格均分 → 灰度质心定方向 → rBRIEF → 汉明+比率检验 → 4 点 DLT + RANSAC。**关键行**：`CIRCLE` 必须按圆周顺序排，否则“连续 9 点”判据失效；`warp` 是反向映射 + 双线性插值；`dlt4` 末尾除以 $H_{22}$，否则平移量带任意尺度。

```python
import numpy as np

POP = np.array([bin(i).count("1") for i in range(256)], dtype=np.uint8)
CIRCLE = np.array([(0, -3), (1, -3), (2, -2), (3, -1), (3, 0), (3, 1), (2, 2), (1, 3),
                   (0, 3), (-1, 3), (-2, 2), (-3, 1), (-3, 0), (-3, -1), (-2, -2), (-1, -3)])


def texture(seed=3, H=180, W=240, cell=12):
    rng = np.random.default_rng(seed)
    blocks = np.kron(rng.integers(20, 240, (H // cell, W // cell)).astype(float),
                     np.ones((cell, cell)))
    return np.clip(blocks + rng.normal(0.0, 3.0, (H, W)), 0, 255)


def warp(img, th, t):
    H, W = img.shape
    yy, xx = np.mgrid[0:H, 0:W].astype(float)
    c, s = np.cos(th), np.sin(th)
    dx, dy = xx - W / 2 - t[0], yy - H / 2 - t[1]
    sx, sy = c * dx + s * dy + W / 2, -s * dx + c * dy + H / 2
    x0, y0 = np.floor(sx).astype(int), np.floor(sy).astype(int)
    fx, fy = sx - x0, sy - y0
    ok = (x0 >= 0) & (x0 + 1 < W) & (y0 >= 0) & (y0 + 1 < H)
    x0, y0 = np.clip(x0, 0, W - 2), np.clip(y0, 0, H - 2)
    out = ((1 - fx) * (1 - fy) * img[y0, x0] + fx * (1 - fy) * img[y0, x0 + 1]
           + (1 - fx) * fy * img[y0 + 1, x0] + fx * fy * img[y0 + 1, x0 + 1])
    out[~ok] = 0.0
    return out


def fast9(img, thr=20.0):
    H, W = img.shape
    cand = []
    for y in range(3, H - 3):
        for x in range(3, W - 3):
            c = img[y, x]
            v = img[y + CIRCLE[:, 1], x + CIRCLE[:, 0]]
            best = 0
            for m in (v > c + thr, v < c - thr):
                run = 0
                for k in range(32):
                    run = run + 1 if m[k % 16] else 0
                    best = max(best, run)
            if best >= 9:
                cand.append((float(np.abs(v - c).sum()), x, y))
    return cand


def harris(img, x, y, k=0.04):
    p = img[y - 2:y + 3, x - 2:x + 3]
    gx, gy = p[1:4, 2:5] - p[1:4, 0:3], p[2:5, 1:4] - p[0:3, 1:4]
    sxx, syy, sxy = (gx * gx).sum(), (gy * gy).sum(), (gx * gy).sum()
    return sxx * syy - sxy * sxy - k * (sxx + syy) ** 2


def pick(cands, img, cell=16, per_cell=3):
    best = {}
    for _, x, y in cands:
        best.setdefault((y // cell, x // cell), []).append((harris(img, x, y), x, y))
    out = []
    for key in best:
        out += [(x, y) for _, x, y in sorted(best[key], reverse=True)[:per_cell]]
    return sorted(out)


def describe(img, kps, pairs, k=5, R=15):
    p = np.pad(img, k // 2, mode="edge")
    H, W = img.shape
    b = sum(p[dy:dy + H, dx:dx + W] for dy in range(k) for dx in range(k)) / (k * k)
    yy, xx = np.mgrid[-R:R + 1, -R:R + 1]
    m = (xx * xx + yy * yy) <= R * R
    d = np.zeros((len(kps), len(pairs)), dtype=np.uint8)
    for i, (x, y) in enumerate(kps):
        win = np.where(m, img[y - R:y + R + 1, x - R:x + R + 1], 0.0)
        th = np.arctan2(float((yy * win).sum()), float((xx * win).sum()))
        c, s = np.cos(th), np.sin(th)
        for j, (x1, y1, x2, y2) in enumerate(pairs):
            ax, ay = int(round(c * x1 - s * y1)) + x, int(round(s * x1 + c * y1)) + y
            bx, by = int(round(c * x2 - s * y2)) + x, int(round(s * x2 + c * y2)) + y
            if 0 <= ax < W and 0 <= ay < H and 0 <= bx < W and 0 <= by < H:
                d[i, j] = 1 if b[ay, ax] < b[by, bx] else 0
    return np.packbits(d, axis=1)


def match(A, B, ratio=0.85):
    D = POP[np.bitwise_xor(A[:, None, :], B[None, :, :])].sum(axis=2).astype(np.int32)
    idx = np.argsort(D, axis=1)
    ok = D[np.arange(len(A)), idx[:, 0]] < ratio * D[np.arange(len(A)), idx[:, 1]]
    return np.stack([np.nonzero(ok)[0], idx[ok, 0]], axis=1), D


def apply_h(Hm, pts):
    ph = np.hstack([pts, np.ones((len(pts), 1))]) @ Hm.T
    return ph[:, :2] / ph[:, 2:3]


def dlt4(src, dst):
    A = []
    for (x, y), (u, v) in zip(src, dst):
        A += [[x, y, 1, 0, 0, 0, -u * x, -u * y, -u], [0, 0, 0, x, y, 1, -v * x, -v * y, -v]]
    Hm = np.linalg.svd(np.asarray(A))[2][-1].reshape(3, 3)
    return Hm / Hm[2, 2]


img0 = texture()
th_gt, t_gt = np.radians(10.0), np.array([12.0, -8.0])
img1 = warp(img0, th_gt, t_gt)
keep = lambda ps: [p for p in ps if 18 <= p[0] < 222 and 18 <= p[1] < 162]
kp0, kp1 = keep(pick(fast9(img0), img0)), keep(pick(fast9(img1), img1))
pairs = np.random.default_rng(11).integers(-15, 16, size=(256, 4))
D0, D1 = describe(img0, kp0, pairs), describe(img1, kp1, pairs)
m, D = match(D0, D1)
src = np.array([kp0[i] for i in m[:, 0]], dtype=float)
dst = np.array([kp1[i] for i in m[:, 1]], dtype=float)
best, best_n, rng = np.zeros(len(src), dtype=bool), -1, np.random.default_rng(1)
for _ in range(600):
    k = rng.choice(len(src), 4, replace=False)
    inl = np.linalg.norm(apply_h(dlt4(src[k], dst[k]), src) - dst, axis=1) < 3.0
    best, best_n = (inl, int(inl.sum())) if inl.sum() > best_n else (best, best_n)
Hm = dlt4(src[best], dst[best])
err = np.linalg.norm(apply_h(Hm, src) - dst, axis=1)
inl, c = err < 3.0, np.array([119.5, 89.5])
Rg = np.array([[np.cos(th_gt), -np.sin(th_gt)], [np.sin(th_gt), np.cos(th_gt)]])
print("角点 A/B = %d/%d, 描述子 = %d bit, 匹配 = %d, 汉明中位数 = %d"
      % (len(kp0), len(kp1), D0.shape[1] * 8, len(m), int(np.median(D[m[:, 0], m[:, 1]]))))
print("内点 = %d/%d (%.2f), RMSE = %.3f px, 旋转 = %.2f deg (真值 %.2f)"
      % (inl.sum(), len(inl), inl.mean(), np.sqrt((err[inl] ** 2).mean()),
         np.degrees(np.arctan2(Hm[1, 0], Hm[0, 0])), np.degrees(th_gt)))
print("等效平移 = (%.2f, %.2f), 理论 (%.2f, %.2f)" % (Hm[0, 2], Hm[1, 2], *(c - Rg @ c + t_gt)))
kd = np.array([np.packbits(np.array([1 if img0[y + y1, x + x1] < img0[y + y2, x + x2] else 0
                                     for (x1, y1, x2, y2) in pairs], dtype=np.uint8))
               for (x, y) in kp0])
print("方向不校正时匹配 = %d (校正后 %d)" % (len(match(kd, D1)[0]), len(m)))
```

```powershell
python .\ORB特征实验.py          # Windows PowerShell
python3 ./ORB特征实验.py         # Linux
```

预期输出（实测，Python 3.15 + NumPy 2.5）：

```
角点 A/B = 339/341, 描述子 = 256 bit, 匹配 = 187, 汉明中位数 = 14
内点 = 174/187 (0.93), RMSE = 0.678 px, 旋转 = 9.97 deg (真值 10.00)
等效平移 = (30.19, -26.97), 理论 (29.36, -27.39)
方向不校正时匹配 = 27 (校正后 187)
```

判据：内点率 >0.9、旋转误差 <0.5°；**最后一行最关键**，去掉方向校正匹配数从 187 掉到 27，直接证明灰度质心在起作用。等效平移含 $c-Rc$ 项，因为合成变换绕图像中心旋转。落地时固定分辨率与金字塔配置，让特征数、耗时、阈值可复现。

## 7. 实验（无硬件可复现）

- 目标与步骤：验证旋转不变性、比率检验与 RANSAC 一致性。存为 `ORB特征实验.py` 运行，再把 `th_gt` 改 30°、`ratio` 改 0.6、`fast9` 的 `thr` 改 40 各重跑一次。
- 预期与判据：10° 时匹配 187、内点率 0.93；30° 匹配数下降但内点率 >0.8；`ratio=0.6` 匹配减少、内点率上升；`thr=40` 角点明显减少。旋转误差 <0.5°，内点 RMSE <1.5 px，方向校正后匹配数至少是未校正的 5 倍。
- 标注：【理论推导】+【仿真验证】；真机需加【真实硬件】：同场景左右各转 15° 拍两张，白墙场景失败属正常。

## 8. 测试与故障排查

| 指标 | 定义 | 正常区间 | 异常含义 |
|---|---|---|---|
| 特征数 | 检出点数 | 300–1000（VGA） | <100：纹理不足或阈值过高 |
| 匹配数 | 过比率检验对数 | 50–500 | 骤降：光照/尺度变化或描述子坏 |
| 内点率 | $N_{in}/N_{match}$ | >0.7 | <0.5：重复纹理或模型错 |
| 内点 RMSE | 重投影误差均方根 | <1.5 px | 大：标定、畸变或时间不同步 |
| 单帧耗时 | 提取+匹配 | 5–30 ms（CPU, VGA） | 超预算：降 `nfeatures` 或减层 |

| 现象 | 层次 | 证据 | 验证 |
|---|---|---|---|
| 特征数掉到几十 | 图像 | 直方图集中在一端 | 打印曝光与均值，锁曝光复测 |
| 匹配多但内点率极低 | 场景 | 画面有重复纹理 | 遮掉一半画面再匹配 |
| 内点 RMSE 系统性偏大 | 标定/时间 | 畸变未校正、时间戳错位 | 去畸变图重跑、静止与高速对比 |

三个真实故障模式：

1. **金字塔层与内参不同步**。只在第 0 层提特征却照抄 `octave` 给下游，PnP 按 $s^l$ 缩放坐标，位姿整体偏。证据：平移误差与层号强相关。
2. **采样越界**。`edgeThreshold` 调小后旋转采样点落到图外，若用 0 填充，描述子一半 bit 恒为 0，与任何点都“像”。证据：汉明距离异常集中在 128 附近。
3. **RANSAC 阈值不随分辨率缩放**。1280×720 的 3 px 等价于 640×360 的 1.5 px，换分辨率不换阈值会让内点率虚高或虚低。证据：两种分辨率的 $N_{in}$ 不成比例。

## 9. 常见误区

1. **“特征越多越好”**。误配与耗时同步上升，`nfeatures` 是上限+网格均分，盲目调大会在弱纹理区硬凑点。
2. **“ORB 完全旋转不变”**。只是近似；灰度质心在对称纹理上会跳变，超过 45° 方向误差明显。
3. **“汉明距离小就一定对”**。重复纹理下不同位置的描述子几乎相同，必须几何验证。
4. **“比率阈值越小越安全”**。太小会筛掉正确匹配，点数不足反而让位姿求解退化。
5. **“先缩图再提特征，内参不管”**。缩放改变有效焦距，必须同步缩放内参。

## 10. 自测与面试

**概念**：Harris 为什么用 $\det M-k(\operatorname{tr}M)^2$ 而不算特征值？
答：$2\times2$ 对称阵特征值要解二次方程并开方，逐像素做太贵。$\det=\lambda_1\lambda_2$、$\operatorname{tr}=\lambda_1+\lambda_2$，组合即可判断两个特征值是否都大；$k$ 同时压低“一大一小”（边）的响应，因为此时 $\det\approx0$ 而 $\operatorname{tr}^2$ 很大，$R$ 变负。

**原理**：二进制描述子为什么对光照不敏感？
答：每位只记录两个采样点谁更亮，是**序关系**而非绝对灰度：亮度平移不改变序，小幅增益也不改变序。敏感的是局部对比度反转（反光）和噪声导致的“几乎相等”，所以要先平滑再比较。

**工程**：640×360、ARM 上要把提取+匹配压到 15 ms，按什么顺序动参数？
答：先降 `nfeatures`（500→300），再减 `nlevels`（8→5，前提是尺度变化小于 2 倍），然后用上一帧位姿限制搜索区域，最后才降分辨率——降分辨率会同步改变内参与所有像素阈值。每改一项都要复测内点率。

**排障**：走廊里内点率从 0.85 掉到 0.2，特征数正常，怎么定位？
答：特征数正常说明纹理与曝光没问题。先看内点像素分布，集中在少数行列就是重复纹理；再看内点方向分布是否近似共线（几何退化）；最后用轮速/IMU 给初值、改用带先验的本质矩阵。修复靠引入非重复特征源，不是继续调 RANSAC 阈值。

## 11. 关联

- 前置：[[08-感知、定位与导航/01-机器人感知/相机模型与图像形成|相机模型]]、[[02-数学基础/02-线性代数/特征值与矩阵分解SVD|SVD]]、[[02-数学基础/04-数值计算与优化/最小二乘与正规方程|最小二乘]]。
- 下游：[[08-感知、定位与导航/04-视觉SLAM/视觉里程计与特征法|视觉里程计]]、[[08-感知、定位与导航/02-SLAM基础/SLAM前端与数据关联|SLAM 前端]]、[[08-感知、定位与导航/04-视觉SLAM/ORB-SLAM3系统剖析|ORB-SLAM3]]。
- 协作：[[08-感知、定位与导航/02-SLAM基础/回环检测与重定位|回环检测]]（词袋建立在描述子上）、[[08-感知、定位与导航/01-机器人感知/点云配准ICP|点云配准]]。
- 跨模块与测试：[[08-感知、定位与导航/01-机器人感知/视觉与激光融合感知|视觉与激光融合]]、[[09-AI与具身智能/02-计算机视觉/目标检测YOLO系列|学习型检测]]、[[10-机器人测试与验证/00-机器人测试体系|测试体系]]、[[04-硬件与传感器/03-视觉传感器/相机标定与畸变校正|相机标定]]。

## 12. 参考资料

- Rublee E. et al., "ORB: An efficient alternative to SIFT or SURF", ICCV 2011。
- Rosten E., Drummond T., "Machine Learning for High-Speed Corner Detection", ECCV 2006（FAST-9）。
- Calonder M. et al., "BRIEF: Binary Robust Independent Elementary Features", ECCV 2010；Harris C., Stephens M., "A Combined Corner and Edge Detector", 1988。
- OpenCV 官方文档，ORB class reference，https://docs.opencv.org/4.x/d1/d89/tutorial_py_orb.html ，访问日期 2026-12-03。
- 具体平台耗时随 CPU 与参数变化很大，不给固定数字，以实测为准【待验证】。
