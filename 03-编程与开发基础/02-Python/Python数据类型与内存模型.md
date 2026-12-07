---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# Python 数据类型与内存模型（Data Types & Memory Model）

> 解释“为什么改了一个变量另一个也变了”“为什么列表越跑越大”“为什么 dict 查得快”，并给出可运行实验。

## 1. 为什么需要它

机器人 Python 代码里的 bug，一半以上来自对“对象与引用”的误解：

- 把 `self.cloud` 传给滤波函数，滤波函数里 `cloud.remove(...)`，原始点云被改掉了，下一帧建图错乱。
- 默认参数写成 `def add(points=[])`，第二次调用时上次的数据还在。
- 缓存字典 `cache[key] = np.zeros(...)` 永不清理，跑 6 小时后被 OOM 杀掉。
- 用 `list` 做 10 万点云的去重，耗时 20 秒；换成 `set` 只要 20 ms。
- 多线程共享一个 list，`append` 偶尔丢数据。

要写出“能长期跑”的机器人节点，必须清楚：**变量是名字，不是盒子**；可变对象在函数间传递的是引用；不同容器的时间复杂度差几个数量级；引用计数与循环垃圾回收决定内存何时归还。

与 C++ 对比：Python 没有“值语义”的默认行为，赋值从不拷贝，函数参数永远传引用（更准确说传对象引用）。C++ 程序员最容易在这里翻车。

## 2. 前置知识与边界

- 基本语法：`def`、`class`、`for`、异常处理。
- 进程内存布局（栈/堆）概念，见 [[03-编程与开发基础/03-C++/C++内存模型与指针]]（对照阅读效果最好）。
- 程序如何观测内存：`ps`、`/proc/<pid>/status`，见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。

背景见 [[03-编程与开发基础/00-机器人软件工程基础]]。

**不覆盖**：CPython 解释器源码、`__slots__` 之外的对象布局细节、PyPy/CPython 3.13 自由线程模式的差异、C 扩展的引用计数协议。文中以 **CPython 3.10–3.12** 为准。

## 3. 直观理解

### 3.1 变量是便利贴，不是盒子

`a = [1, 2]` 的真实含义：内存里创建一个 list 对象，把便利贴 `a` 贴到它上面。`b = a` 是把另一张便利贴贴到**同一个对象**上，不是复制对象。`b.append(3)` 后 `a` 也会看到 `3`。

```python
a = [1, 2]
b = a
b.append(3)
print(a, id(a) == id(b))     # [1, 2, 3] True
c = a[:]                     # 浅拷贝: 新对象
c.append(4)
print(a, c)                  # [1, 2, 3] [1, 2, 3, 4]
```

`id()` 返回对象身份（CPython 中即内存地址）。`a[:]`、`list(a)`、`a.copy()` 都是**浅拷贝**：只复制一层容器，里面元素仍指向原对象。

### 3.2 不可变对象为什么“看起来能改”

```python
s = "robot"
t = s
s += "-arm"
print(s, t)                  # robot-arm robot
print(id(s) == id(t))        # False
```

字符串、数字、元组、`frozenset`、`bytes` 不可变。`s += ...` 不是原地修改，而是**创建新对象并移动便利贴**。所以“共享不可变对象”永远安全，这是它能做 dict 键、能做默认参数的根本原因。

### 3.3 手算一次浅拷贝的代价

浅拷贝 100 万个元素的 list：只复制 8 字节指针 × 100 万 ≈ 8 MB，约几毫秒。深拷贝（`copy.deepcopy`）会递归复制每个元素，若元素是 numpy 数组（每个 100 KB），总复制量可达 100 GB —— 这就是“为什么深拷贝点云会卡死”。

## 4. 原理与数学

### 4.1 PyObject 与引用计数

每个 Python 对象头部有：引用计数 `ob_refcnt` 与类型指针 `ob_type`。赋值、传参、放入容器都会 `+1`，离开作用域、重新赋值、容器销毁会 `-1`。计数归零立即释放。

循环引用（`a.parent = b; b.child = a`）无法靠计数释放，由**分代垃圾回收器（GC）**周期性扫描处理。可用 `gc.get_objects()`、`gc.collect()` 观察。

### 4.2 容器复杂度

设元素数 $n$：

| 操作 | list | dict | set | deque |
| --- | --- | --- | --- | --- |
| 索引访问 | $O(1)$ | — | — | $O(n)$ |
| 按 key 查找 | $O(n)$ | $O(1)$ 均摊 | $O(1)$ 均摊 | — |
| 尾部追加 | $O(1)$ 均摊 | $O(1)$ 均摊 | $O(1)$ 均摊 | $O(1)$ |
| 头部插入 | $O(n)$ | — | — | $O(1)$ |
| 删除中间元素 | $O(n)$ | $O(1)$ | $O(1)$ | $O(n)$ |
| 有序遍历 | 有序 | 插入序（3.7+） | 无序 | 有序 |

dict 的 $O(1)$ 来自哈希表：`hash(key)` 取模定位桶，冲突用开放寻址探测。均摊 $O(1)$ 的前提是哈希函数均匀；自定义类若实现很差的 `__hash__`（比如全返回常量），会退化成 $O(n)$。

### 4.3 为什么 list 头部插入是 $O(n)$

list 是连续数组，头部插入要把后面所有指针右移一位，$n$ 次拷贝。队列场景应使用 `collections.deque`（双向链表块），`appendleft`/`popleft` 都是 $O(1)$。机器人里“传感器帧队列”用 `deque(maxlen=N)` 是最常见写法：

```python
from collections import deque
q = deque(maxlen=100)      # 满后自动丢最旧, 不会无限增长
q.append(1)
```

## 5. 内部实现与数据流

```mermaid
flowchart LR
    A["变量名 a"] --> B["list 对象 (refcnt=2)"]
    C["变量名 b"] --> B
    B --> D["元素指针 -> int 对象 1"]
    B --> E["元素指针 -> int 对象 2"]
    F["浅拷贝 a[:]"] --> G["新 list (独立指针数组)"]
    G --> D
    G --> E
    H["深拷贝 deepcopy"] --> I["新 list + 新元素对象"]
```

关键点：浅拷贝后两个 list 的**指针数组独立**，但指向的元素相同；深拷贝连元素一起复制，代价随嵌套深度爆炸。

### 生成器与惰性求值

`yield` 的函数返回生成器，每次 `next()` 才计算一个值，内存 $O(1)$ 而不是 $O(n)$：

```python
def frames(path):
    with open(path, "r", encoding="utf-8") as f:
        for line in f:                 # 逐行读, 不整体加载
            yield line.rstrip("\n")

total = sum(1 for _ in frames("scan.log"))
```

处理 GB 级 bag 索引文件时，生成器与逐行读是唯一可行方式。

## 6. 工程实现

### 6.1 拷贝的三层

```python
import copy

shallow = data[:]              # 浅拷贝
deep = copy.deepcopy(data)     # 深拷贝, 递归
same = data                    # 不拷贝, 同一对象
```

工程约定：**接口默认不修改入参**；确需修改时在文档里写清楚，或在函数开头 `data = data.copy()`。点云、图像这类大数组永远不要深拷贝，用 NumPy 视图或显式 `np.array(x, copy=True)`。

### 6.2 可变默认参数陷阱

```python
def add_point(p, points=[]):        # 错: 默认值只创建一次
    points.append(p)
    return points

print(add_point(1))   # [1]
print(add_point(2))   # [1, 2]  <- 不是 [2]
```

正确写法：

```python
def add_point(p, points=None):
    if points is None:
        points = []
    points.append(p)
    return points
```

原因：默认参数在**函数定义时**求值一次，绑定到函数对象的 `__defaults__`，之后每次调用都复用同一对象。

### 6.3 内存观测

```python
import sys, tracemalloc, gc

print(sys.getsizeof([0] * 1000))     # 容器本身字节数, 不含元素
tracemalloc.start()
snap1 = tracemalloc.take_snapshot()
# ... 跑一段业务 ...
snap2 = tracemalloc.take_snapshot()
for stat in snap2.compare_to(snap1, "lineno")[:5]:
    print(stat)
print("cyclic garbage:", len(gc.garbage))
```

`sys.getsizeof` 只算对象自身（list 是指针数组），不算元素；统计真实占用要用 `tracemalloc` 或 `pympler`。`compare_to(..., "lineno")` 按代码行聚合增长，是定位泄漏最快的入口。

### 6.4 机器人场景落地

- **点云与图像**：用 NumPy 数组 + 视图切片，避免 `list` 存点；每帧只保留必要字段（`x,y,z,intensity` 而非整个对象）。
- **回调缓冲**：`deque(maxlen=N)` + 显式丢弃计数，别用无限 `list.append`。
- **缓存**：`functools.lru_cache(maxsize=...)` 或 `cachetools`，一定要设上限，否则等价于泄漏。
- **异常**：捕获具体异常（`except (ValueError, KeyError)`），不要裸 `except:`，它会连 `KeyboardInterrupt` 一起吞掉，导致 `Ctrl+C` 无效。

## 7. 实验（无硬件可复现）

【仿真验证】只需 CPython 3.10+。

### 实验 A：引用、浅拷贝与深拷贝

```python
import copy
a = [[1, 2], [3, 4]]
b = a
c = a[:]
d = copy.deepcopy(a)
a[0][0] = 99
print("a", a); print("b", b); print("c", c); print("d", d)
print("ids", id(a) == id(b), id(a) == id(c))
```

预期：`b` 与 `a` 完全相同（同一对象）；`c` 的外层是新的但内层共享，所以 `c[0][0]` 也是 99；`d` 保持 `1`。判据：能画出四层引用图并预测输出后再运行。

### 实验 B：list 与 set 的查找差距

```python
import time, random
n = 100_000
data = [random.randrange(10**9) for _ in range(n)]
target = data[-1]

t0 = time.perf_counter(); found = target in data; t1 = time.perf_counter()
print(f"list  {t1-t0:.4f}s {found}")

s = set(data)
t0 = time.perf_counter(); found = target in s; t1 = time.perf_counter()
print(f"set   {t1-t0:.6f}s {found}")
```

预期：list 毫秒级、set 微秒级，差距 100–1000 倍。判据：能解释这是 $O(n)$ 与 $O(1)$ 的差别，并算出 10 万点的规模下“每帧都查一次”会累积成多少毫秒。

### 实验 C：内存泄漏定位

```python
import tracemalloc
cache = {}
tracemalloc.start()
s1 = tracemalloc.take_snapshot()
for i in range(20000):
    cache[i] = bytearray(1024)      # 故意无上限增长
s2 = tracemalloc.take_snapshot()
for stat in s2.compare_to(s1, "lineno")[:3]:
    print(stat)
```

预期输出形如 `... file.py:7: size=19.5 MiB (+19.5 MiB), count=20000`，直接指到第 7 行。判据：能把它改成 `deque(maxlen=1000)` 或 `lru_cache(maxsize=1000)` 并验证增长停止。

## 8. 测试与故障排查

### 8.1 指标与判据

| 指标 | 方法 | 正常 | 异常 |
| --- | --- | --- | --- |
| RSS 增长 | `ps -o rss= -p <pid>` 每 10 s 采样 | 稳定波动 | 线性增长=泄漏 |
| 对象数 | `len(gc.get_objects())` | 稳定 | 持续增长 |
| 容器长度 | 关键 list/dict 的 `len` | 有上限 | 无界增长 |
| 单帧耗时 | `time.perf_counter` 打点 | 稳定 | 随运行时长上升=容器变大 |

### 8.2 故障树

```text
现象: 内存持续增长 / 数据被意外修改
├─ 无界容器: 缓存 dict / list.append 无上限 -> 加 maxlen 或淘汰策略
├─ 循环引用: 对象互相持有 -> gc.collect() 后仍不降, 用 gc.get_referrers 查
├─ 全局注册表: 回调/信号槽只加不减 -> 检查 connect/disconnect
├─ 大对象复制: deepcopy 点云/图像 -> 改视图或 copy=False
└─ 意外共享: 默认参数 / 类属性是可变对象 -> 移到 __init__ 里创建
```

### 8.3 三个真实故障模式

**故障 1：滤波后原始点云被改**。现象：可视化里历史帧越来越“干净”，建图丢特征。证据：函数内出现 `cloud.remove`、`cloud.sort`、`arr *= 2` 等原地操作。根因：list 传引用、NumPy 切片是视图。修法：接口约定不改入参；需要改时先 `list(x)` / `np.array(x, copy=True)`；用不可变元组表达“只读数据”。

**故障 2：默认参数导致状态跨调用残留**。现象：单测单独跑通过，连续跑第二个用例失败。证据：`def f(x, buf=[])`。根因：默认值在定义时求值一次。修法：`buf=None` 再在函数内创建；或用 `dataclass(frozen=True)` 表达不可变配置。

**故障 3：几小时后被 OOM 杀掉**。现象：退出码 137，无异常栈。证据：`tracemalloc` 显示某行线性增长，通常是无淘汰的缓存或日志列表。修法：所有缓存设上限并统计命中率/淘汰数；队列用 `deque(maxlen=)`；定期打印关键容器 `len`；把“内存增长率”加入长稳测试指标。

## 9. 常见误区

1. **“`b = a` 是复制”**：不是，只是多了一张便利贴。要复制用 `a.copy()`、`a[:]` 或 `copy.deepcopy`。
2. **“`==` 和 `is` 差不多”**：`==` 比较值（调用 `__eq__`），`is` 比较身份。判断 `None` 用 `is None`；比较数值用 `==`。小整数与短字符串有缓存，`is` 偶尔“碰巧为真”，不能依赖。
3. **“list 什么都能干，不用选容器”**：头部插入 $O(n)$、成员查找 $O(n)$。队列用 `deque`，去重/查找用 `set`/`dict`，键值缓存用 `dict`。
4. **“Python 有 GC 就不会泄漏”**：引用计数释放不了循环引用以外的“逻辑泄漏”（容器一直持有对象）。GC 只解决不可达环，不解决“可达但你不需要”。
5. **“异常处理写 `except:` 最省事”**：会吞掉 `KeyboardInterrupt`/`SystemExit`，让 `Ctrl+C` 失效、进程无法优雅退出。至少写 `except Exception:` 并记录日志。

## 10. 自测与面试

**题 1（概念）** 执行 `a = [1,2]; b = a; b += [3]` 与 `b = b + [3]` 后，`a` 分别是什么？

答：`+=` 对 list 调用 `__iadd__`，是原地 `extend`，`a` 变成 `[1,2,3]`；`b = b + [3]` 调用 `__add__` 生成新 list 并重新绑定 `b`，`a` 仍是 `[1,2]`。这解释了“为什么有时函数内 `+=` 能改到外部变量”。

**题 2（原理）** dict 的查找为什么是 $O(1)$？什么情况下会退化？

答：`hash(key)` 得到整数，对表长取模定位桶，命中即返回；冲突用开放寻址（CPython 用扰动探测）继续找。平均 $O(1)$ 依赖哈希均匀与负载因子受控（超过 2/3 会扩容重排）。若自定义类实现糟糕的 `__hash__`（恒定值）或大量键哈希冲突，探测链变长，退化为 $O(n)$。

**题 3（工程）** 一个 10 万点的点云，每帧要去重并判断某点是否存在。给出容器选择与复杂度分析。

答：用 `set` 存元组坐标 `(round(x,3), round(y,3), round(z,3))`：构建 $O(n)$，单次查找均摊 $O(1)$；若用 list，单次查找 $O(n)$，10 万点每帧查一次即 $10^{10}$ 次比较，不可接受。注意浮点坐标要先量化再哈希，否则相同物理点因末位差异被当作不同点。

**题 4（排障）** 节点 RSS 每 10 分钟涨 30 MB，24 小时后被杀。给出你的定位流程。

答：① 采样确认增长是线性还是阶跃（`ps -o rss=`）；② `tracemalloc` 两个快照 `compare_to(snap, "lineno")` 定位行；③ 检查四类嫌疑：无上限缓存/字典、`list.append` 的日志缓冲、回调注册只加不减、`matplotlib`/`cv2` 对象未释放；④ 若怀疑循环引用，`gc.collect()` 后看 RSS 是否回落，并用 `gc.get_referrers` 找持有者；⑤ 修复后加护栏：容器上限、丢弃计数、RSS 告警，防止复发静默。

## 11. 关联

- 前置：[[03-编程与开发基础/00-机器人软件工程基础]]（数据契约与有界队列）
- 前置：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（RSS、OOM、进程观测）
- 下游：[[03-编程与开发基础/02-Python/NumPy向量化与性能]]（视图与拷贝、广播、内存布局）
- 下游：[[03-编程与开发基础/02-Python/Python面向对象与工程结构]]（类属性、dataclass、可测试结构）
- 协作：[[03-编程与开发基础/03-C++/C++内存模型与指针]]（值语义 vs 引用语义对照）
- 测试：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（用测试锁定“不修改入参”的契约）
- 跨模块：[[08-感知、定位与导航/01-机器人感知/点云滤波与地面分割]]（点云容器的规模与拷贝代价）；[[10-机器人测试与验证/04-稳定性与可靠性/长时间稳定性与可靠性测试]]（内存增长率指标）

## 12. 参考资料

- Python 官方教程 "Data Structures" 与 "More on Lists"，<https://docs.python.org/3/tutorial/datastructures.html>，访问日期 2026-12-03。
- Python 数据模型（对象、类型、引用计数），<https://docs.python.org/3/reference/datamodel.html>，访问日期 2026-12-03。
- `tracemalloc` 与 `gc` 模块文档（快照对比、分代回收），<https://docs.python.org/3/library/tracemalloc.html>，访问日期 2026-12-03。
- CPython 3.13 起提供实验性自由线程构建，GIL 与引用计数行为可能变化，以官方发布说明为准，待核实。
