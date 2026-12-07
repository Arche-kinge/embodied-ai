---
type: knowledge
domain: 09-AI与具身智能
level: advanced
status: active
updated: 2026-12-03
---
# Transformer 完整架构

> 一句话：Transformer 用**自注意力**让序列中任意两个位置直接交互，再堆叠“注意力 + 前馈 + 残差 + 归一化”形成深层网络。它是 LLM、VLM、VLA 的共同骨架。
> 前置：单头注意力的逐项推导见 [[09-AI与具身智能/03-大语言模型/Transformer注意力]]；本笔记讲完整层与整体架构。

## 1. 为什么需要 Transformer

RNN/LSTM 的局限：

- 顺序计算，无法并行。
- 长距离依赖靠隐状态传递，容易衰减。
- 训练慢。

Transformer 的解法：

- 自注意力：每个位置直接看所有位置，路径长度 $O(1)$。
- 矩阵并行：训练时可一次算完整个序列。

代价：注意力复杂度 $O(n^2)$，长序列昂贵。

## 2. 前置知识

- 矩阵乘法与转置：[[02-数学基础/02-线性代数/向量空间与矩阵运算]]
- softmax 与梯度：[[09-AI与具身智能/01-人工智能基础/神经网络与前向传播]]
- 单头注意力：[[09-AI与具身智能/03-大语言模型/Transformer注意力]]
- 损失与优化：[[09-AI与具身智能/01-人工智能基础/损失函数与优化器]]

## 3. 缩放点积注意力

输入 $X\in\mathbb{R}^{n\times d}$，投影：

$$
Q=XW_Q,\quad K=XW_K,\quad V=XW_V
$$

注意力：

$$
\text{Attention}(Q,K,V)=\text{softmax}\!\left(\frac{QK^\top}{\sqrt{d_k}}\right)V
$$

| 符号 | 含义 |
|---|---|
| $n$ | 序列长度 |
| $d$ | 模型维度 |
| $d_k$ | 每个头的维度 |
| $QK^\top$ | $n\times n$ 相似度矩阵 |
| $\sqrt{d_k}$ | 缩放，防止点积过大导致 softmax 饱和 |

**为什么除以 $\sqrt{d_k}$**：若 $q,k$ 各分量独立零均值方差 1，点积方差为 $d_k$；除以 $\sqrt{d_k}$ 后方差回到 1，softmax 不会过度尖锐。

## 4. 多头注意力

把 $d$ 维分成 $h$ 个头，每头维度 $d_k=d/h$：

$$
\text{head}_i=\text{Attention}(QW_Q^i,KW_K^i,VW_V^i)
$$
$$
\text{MultiHead}(Q,K,V)=\text{Concat}(\text{head}_1,\dots,\text{head}_h)W_O
$$

**为什么多头**：不同头可以关注不同关系（语法、指代、空间位置）。总计算量与单头同维度相近。

## 5. 一个 Transformer 层

```mermaid
flowchart TB
  X[输入 x] --> MHA[多头自注意力]
  X --> ADD1[残差相加]
  MHA --> ADD1
  ADD1 --> LN1[LayerNorm]
  LN1 --> FFN[前馈网络]
  LN1 --> ADD2[残差相加]
  FFN --> ADD2
  ADD2 --> LN2[LayerNorm]
  LN2 --> Y[输出]
```

### 5.1 残差连接

$$
y=x+\text{Sublayer}(x)
$$

作用：让梯度有直接通路，缓解深层退化。没有残差，几十层很难训练。

### 5.2 LayerNorm

对每个样本的特征维度归一化：

$$
\text{LN}(x)=\gamma\odot\frac{x-\mu}{\sqrt{\sigma^2+\epsilon}}+\beta
$$

其中 $\mu,\sigma^2$ 在特征维上计算。与 BatchNorm 不同，它不依赖 batch，适合变长序列。

**Pre-LN vs Post-LN**：Pre-LN 把归一化放在子层前，训练更稳定，是现代 LLM 常用形式。

### 5.3 前馈网络

逐位置的两层 MLP：

$$
\text{FFN}(x)=\max(0,xW_1+b_1)W_2+b_2
$$

中间维度通常是 $4d$。它提供非线性变换与特征组合。

## 6. 位置编码

自注意力本身不知道顺序，需要注入位置信息。

### 6.1 正弦位置编码

$$
PE_{(pos,2i)}=\sin\!\left(\frac{pos}{10000^{2i/d}}\right),\qquad
PE_{(pos,2i+1)}=\cos\!\left(\frac{pos}{10000^{2i/d}}\right)
$$

性质：相对位置可由线性变换表示；可外推到更长序列（有限）。

### 6.2 可学习位置编码

每个位置一个向量，简单但受最大长度限制。

### 6.3 RoPE（旋转位置编码）

把位置信息编码为对 $q,k$ 的旋转，使注意力分数只依赖相对位置。现代 LLM 常用，细节见 [[09-AI与具身智能/03-大语言模型/Tokenization与位置编码]]。

## 7. 编码器与解码器

| 结构 | 组成 | 用途 |
|---|---|---|
| Encoder-only | 多层自注意力 | 理解/分类（BERT） |
| Decoder-only | 带因果掩码的自注意力 | 生成（GPT） |
| Encoder-Decoder | 编码器 + 交叉注意力解码器 | 翻译、多模态 |

因果掩码：位置 $i$ 只能看 $\le i$ 的位置，保证自回归生成不泄漏未来。

## 8. 参数量估算

单层参数量（近似）：

$$
\underbrace{4d^2}_{\text{QKVO}}+\underbrace{2d^2}_{\text{FFN 若 }4d\to d}+\text{LayerNorm}
$$

更准确：注意力 $4d^2$，FFN $8d^2$（$d\to4d\to d$），合计约 $12d^2$ 每层。

例：$d=768$，12 层：$12\times768^2\times12\approx 85\text{M}$。这就是 BERT-base 量级的来源。

## 9. 手算一个注意力

设 $n=2$，$d_k=2$：

$$
Q=\begin{bmatrix}1&0\\0&1\end{bmatrix},\quad
K=\begin{bmatrix}1&0\\0&1\end{bmatrix},\quad
V=\begin{bmatrix}1&2\\3&4\end{bmatrix}
$$

$$
QK^\top=\begin{bmatrix}1&0\\0&1\end{bmatrix},\quad
\frac{QK^\top}{\sqrt2}=\begin{bmatrix}0.707&0\\0&0.707\end{bmatrix}
$$

softmax 每行：

第一行 $e^{0.707}=2.028,\ e^{0}=1$ → 权重 $(0.670,0.330)$。
第二行 $(0.330,0.670)$。

输出第一行：

$$
0.670\cdot(1,2)+0.330\cdot(3,4)=(1.66,2.66)
$$

**直觉**：每个位置按相似度加权混合其他位置的值。

## 10. NumPy 实现（单层）

```python
import numpy as np

def softmax(x):
    x = x - x.max(axis=-1, keepdims=True)
    e = np.exp(x)
    return e / e.sum(axis=-1, keepdims=True)

def attention(Q, K, V, mask=None):
    dk = Q.shape[-1]
    s = Q @ K.T / np.sqrt(dk)
    if mask is not None:
        s = np.where(mask, s, -1e9)
    return softmax(s) @ V

rng = np.random.default_rng(0)
n, d = 4, 8
X = rng.normal(size=(n, d))
Wq, Wk, Wv = (rng.normal(scale=0.1, size=(d, d)) for _ in range(3))
out = attention(X @ Wq, X @ Wk, X @ Wv)
print(out.shape)  # (4, 8)
```

解释：`X @ Wq` 得到查询；`s` 是相似度；mask 用 `-1e9` 屏蔽；输出形状与输入一致。**判据**：形状正确，改变输入输出变化。

## 11. 机器人中的位置

| 模型 | 用法 |
|---|---|
| ViT | 图像 patch 序列 |
| VLM | 视觉 token + 文本 token |
| VLA | 动作 token 或动作头 |
| 策略 Transformer | 观测序列 → 动作块 |

## 12. 测试与故障排查

| 现象 | 可能原因 | 验证 |
|---|---|---|
| loss 不降 | 学习率/初始化/掩码错 | 小数据过拟合 |
| 输出忽略输入 | 注意力全均匀 | 打印注意力矩阵 |
| 生成泄漏未来 | 掩码方向错 | 检查上三角 |
| 长序列 OOM | $O(n^2)$ | 分块/稀疏注意力 |
| 训练不稳定 | Post-LN/无 warmup | 改 Pre-LN |

## 13. 常见误区

1. **“注意力就是解释”**：注意力权重不等于因果重要性。
2. **“多头一定更好”**：头数受维度与数据限制。
3. **“位置编码可有可无”**：没有它模型是置换不变的。
4. **“Transformer 只能做 NLP”**：视觉、动作、点云都能 token 化。
5. **“层数越多越好”**：需要数据、算力与稳定训练技巧。

## 14. 自测与面试

**概念题**：为什么要缩放点积？
答：防止点积方差随维度增大，softmax 饱和导致梯度消失。

**推导题**：写出单层参数量近似并说明来源。
答：注意力 $4d^2$，FFN $8d^2$，共约 $12d^2$。

**工程题**：VLA 用 Transformer 处理图像+语言+动作，序列怎么组织？
答：视觉 token + 文本 token 作为条件，动作 token/动作头输出；注意掩码与位置编码，动作块按时间排列。

## 15. 关联

- 单头注意力：[[09-AI与具身智能/03-大语言模型/Transformer注意力]]
- 位置编码：[[09-AI与具身智能/03-大语言模型/Tokenization与位置编码]]
- 多模态：[[09-AI与具身智能/03-大语言模型/多模态Transformer与视觉Token]]
- VLM：[[09-AI与具身智能/04-视觉语言模型VLM/VLM架构与视觉语言对齐]]
- VLA：[[09-AI与具身智能/05-具身智能/OpenVLA与开源VLA]]
