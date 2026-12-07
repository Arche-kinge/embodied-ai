---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# Linux 进程、线程与调度（Process, Thread & Scheduling）

> 回答“控制周期为什么抖、节点为什么卡死、内存为什么会被杀”，并给出可执行的观测与修复命令。

## 1. 为什么需要它

机器人软件的性能问题几乎都不是算法复杂度问题，而是进程与调度问题：

- 控制循环写 100 Hz，实测周期在 8–25 ms 之间跳，底盘走起来一顿一顿。
- 节点跑几小时后“假死”，`Ctrl+C` 退不掉，只能 `kill -9`。
- Python 里开 8 个线程读 4 路传感器，越跑越慢，CPU 却只用 30%。
- 日志里只有一行 `Killed`，没有异常栈，程序凭空消失——这是 OOM killer 而非崩溃。
- 开发机上正常，机器人上延迟高三倍，因为同机还跑着建图、感知、录包。

不懂进程与调度，只能靠“加 sleep”“换更大 CPU”“重启试试”。懂了就会知道：周期抖动看调度策略与优先级；假死看线程栈与锁；`Killed` 查 cgroup 内存上限；CPU 用不满往往是 GIL 或阻塞 I/O。

与 Windows 对比：Linux 把线程实现为共享地址空间的“轻量进程”（`clone`），进程与线程共用同一套调度器和 `/proc` 观测接口，所以“进程 vs 线程”在 Linux 上更多是隔离性与开销的取舍，而不是两套模型。

## 2. 前置知识与边界

- `/proc` 与文件系统：进程信息以文件形式暴露。见 [[03-编程与开发基础/01-Linux/Linux文件系统与权限]]。
- 地址空间：进程有独立虚拟地址空间，线程共享它。
- 阻塞/非阻塞：`read` 无数据时睡眠，这是调度器介入的时机。

背景见 [[07-ROS与机器人仿真/00-ROS与仿真/Linux for ros2/linux复习]]、[[03-编程与开发基础/00-机器人软件工程基础]]（有界队列与实时路径约定）。

**不覆盖**：CFS 的完整调度数学、cgroup v2 完整配置、CPU 调频与功耗、NUMA 绑核、eBPF 观测。这些只在压榨最后 10% 实时性时涉及。

## 3. 直观理解

### 3.1 进程是带围墙的工厂，线程是厂里的工人

**进程**有独立厂房（虚拟地址空间）、仓库（堆）、工具柜（fd 表）、门禁卡（uid/gid）与工号（PID），别的进程进不来，只能通过管道、共享内存、socket 这些传送带交流。**线程**是同一厂房里的工人，共享仓库与工具柜，各有自己的工作台（栈）和进度记录（寄存器 + PC）。共享带来效率，也带来“两人同改一张工单”的竞态。**协程**是工人自己安排的多任务：切换由程序决定而非内核，开销极小，但任一时刻只有一个在跑，且必须主动让出。

### 3.2 一次 fork 的心智模型

`fork()` 复制出几乎一样的进程，返回值在父进程里是子 PID、子进程里是 0，出错为 -1。复制的是地址空间的**写时复制**语义，所以很快；但子进程一写内存就触发缺页复制，`fork` 一个几十 GB 的进程会突然吃双倍内存。`execve()` **不创建进程**，它把当前进程的地址空间整个换成新程序。所以 shell 执行命令的标准动作是 `fork` + `execve` + 父进程 `wait`。

### 3.3 手算周期抖动

控制周期 $T=10\,\text{ms}$，每周期耗时 $C$ 均值 6 ms、最坏 18 ms：

- 平均利用率 $\rho=\bar{C}/T=0.6$，看起来“CPU 只用 60% 很空闲”；
- 但只要有 1 个周期 $C>T$，该周期就**超期（deadline miss）**，时间戳晚到，下游按“最新可用”处理就产生一次相位跳变。

所以实时性判据从来不是平均值，而是**最坏执行时间（WCET）与周期的关系**：$C_{\max}<T$ 只是必要条件，还要留出被抢占的余量。这就是“CPU 占用 30% 也会抖”的解释——抖动来自被抢占，不来自平均负载。

## 4. 原理与数学

### 4.1 进程控制块与状态

内核为每个进程维护 `task_struct`（PCB），含 PID/TGID、状态、调度实体、内存描述符 `mm`、打开文件表、信号处理表、命名空间、cgroup 归属。`/proc/<pid>/status` 是它的人话版本。

| `ps` 状态 | 含义 | 常见原因 |
| --- | --- | --- |
| `R` | 运行或可运行 | 在跑或排队等 CPU |
| `S` | 可中断睡眠 | 等 I/O、等锁、`sleep` |
| `D` | 不可中断睡眠 | 等磁盘/NFS，`kill -9` 也杀不掉 |
| `T` | 暂停 | `SIGSTOP` 或被调试器挂起 |
| `Z` | 僵尸 | 已退出但父进程没 `wait` |
| `I` | 空闲内核线程 | 无工作 |

看到 `D` 且 `kill -9` 无效，别怀疑 `kill`，去查存储或驱动。

### 4.2 fork / exec / wait 的数据流

```mermaid
flowchart TD
    A["bash: ./node"] --> B["fork() 复制页表 (COW)"]
    B --> C["子进程 execve 替换地址空间"]
    C --> D["装载器映射 ELF 代码/数据/栈"]
    D --> E["main() 开始执行"]
    B --> F["父进程 waitpid 阻塞"]
    E --> G["子进程 exit(code)"]
    G --> H["内核保留退出状态: 僵尸"]
    H --> F
    F --> I["waitpid 回收, 父进程拿到 code"]
```

关键：**僵尸是父进程没回收**，不是子进程“死不干净”。容器里 PID 1 不回收子进程是经典故障。

### 4.3 调度器：CFS 与实时

默认调度类 **CFS（完全公平调度器）** 按权重分配 CPU：每个任务维护虚拟运行时间 `vruntime`，每次选最小者运行，红黑树维护顺序。

- nice 值 $-20\sim19$，越小优先级越高，权重约按 1.25 倍递增。nice 只改**相对份额**，不保证时延。
- CFS 的调度粒度由 `sched_latency_ns`（默认约 6–24 ms，随核数缩放）决定；任务越多时间片越短，切换越频繁。
- 实时类 `SCHED_FIFO`/`SCHED_RR` 优先级 $1\sim99$，**永远抢占** CFS 任务；`SCHED_FIFO` 一旦运行就一直跑，除非阻塞、让出或被更高优先级抢占——写错会直接锁死系统（连 shell 都进不去）。

对控制循环的正确姿势通常是 `SCHED_FIFO` + 中等优先级（如 50）+ 循环内不阻塞 + 看门狗，而不是盲目提到 99。

### 4.4 可调度性判据

采用速率单调（周期越短优先级越高）时，充分条件为

$$\sum_{i=1}^{n}\frac{C_i}{T_i}\le n\left(2^{1/n}-1\right)$$

其中 $C_i$ 为最坏执行时间（s）、$T_i$ 为周期（s）、$n$ 为任务数。$n\to\infty$ 时右端趋于 $\ln 2\approx0.693$，所以经验上**总利用率不超过 70% 才安全**。它只是充分条件，不满足也可能可调度，但作为保守门槛很好用。

## 5. 内部实现与数据流

### 5.1 线程与 GIL

Linux 线程由内核调度，是真正的并行单位；但 **CPython 有全局解释器锁（GIL）**，任一时刻只有一个线程执行字节码。于是：CPU 密集的 Python 多线程**不会加速**，只增加切换开销；I/O 密集（等 socket、等串口）时 GIL 在阻塞处释放，多线程有效；真要并行用 `multiprocessing`（多进程）或把热点下沉到 C++/NumPy（NumPy 内部释放 GIL）。这就是“8 线程越跑越慢、CPU 只 30%”的标准解释。

### 5.2 关键参数

| 参数 | 位置 | 作用 | 调大 | 调小 |
| --- | --- | --- | --- | --- |
| `nice` | 进程属性 | CFS 相对权重 | 更少 CPU 份额 | 更多份额 |
| 实时优先级 | `chrt`/`sched_setscheduler` | 抢占顺序 | 更不易被抢占，也更易饿死系统 | 易被普通任务延迟 |
| `sched_rt_runtime_us` | `/proc/sys/kernel/` | 实时任务每周期 CPU 上限（默认 950000/1000000） | 实时更自由，看门狗更难救 | 强制让出，抖动增加 |
| CPU 亲和 | `taskset` | 允许运行的核 | 更少核、缓存局部性好 | 迁移多、缓存命中差 |

## 6. 工程实现

### 6.1 观测命令

```bash
ps -eo pid,ppid,stat,ni,psr,pcpu,pmem,etime,cmd --sort=-pcpu | head
```

`-e` 所有进程；`-o` 自定义列：`stat` 状态、`ni` nice、`psr` 所在核、`pcpu`/`pmem` 占比、`etime` 已运行时长；`--sort=-pcpu` 按 CPU 降序。

```bash
top -H -p $(pgrep -f my_node | head -1)
```

`-H` 显示**线程**（TID 出现在 PID 列），`-p` 只看指定进程。交互键：`P` 按 CPU、`M` 按内存、`1` 展开每核、`H` 切换线程。

```bash
pidstat -t -p <pid> 1     # 每线程每秒统计 (sysstat)
cat /proc/<pid>/status | grep -E 'State|VmRSS|Threads'
cat /proc/<pid>/wchan /proc/<pid>/stack   # 睡眠在哪个内核函数 / 内核栈(需 root)
```

### 6.2 调度与亲和

```bash
chrt -f 50 ./control_node     # SCHED_FIFO 优先级 50 启动
chrt -p <pid>                 # 查看当前策略与优先级
taskset -c 2,3 ./control_node # 只允许跑在 CPU 2/3
renice -n 10 -p <pid>         # 运行中调低优先级
```

代码内设置（需 root 或 `CAP_SYS_NICE`）：

```python
import os
os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))
os.sched_setaffinity(0, {2, 3})
```

`0` 表示当前线程；报 `PermissionError` 说明缺实时权限（`ulimit -r` 查看 `RLIMIT_RTPRIO`）。

### 6.3 信号与优雅退出

```bash
kill -TERM <pid>   # 请求退出, 可捕获
kill -INT  <pid>   # 等价 Ctrl+C
kill -KILL <pid>   # 强杀, 不可捕获
pkill -f my_node   # 按命令行匹配
```

约定：节点必须处理 `SIGINT`/`SIGTERM`——停止发布、关闭设备、落盘缓存、释放共享内存再退出。`SIGKILL` 只用于已无响应的最后手段，它会让共享内存段、锁文件、CAN 句柄残留，下次启动报“资源忙”。

### 6.4 OOM

内存不足时内核按 `oom_score`（与占用正相关，可用 `oom_score_adj` 调整）选进程杀掉：

```bash
dmesg -T | grep -i -E 'oom|killed process'
journalctl -k | grep -i oom
```

容器里表现为退出码 137（128+9）。用 `cat /sys/fs/cgroup/memory.max` 看上限、`memory.events` 看 `oom` 计数。

## 7. 实验（无硬件可复现）

【仿真验证】普通 Ubuntu 虚拟机可全做。

### 实验 A：观察僵尸进程

```bash
python3 - <<'PY'
import os, time
pid = os.fork()
if pid == 0:
    os._exit(0)      # 子进程立即退出
time.sleep(30)       # 父进程不 wait, 子进程保持僵尸
PY
```

另开终端：`ps -eo pid,ppid,stat,cmd | awk '$3 ~ /Z/'`。预期一行 `Z` + `[python3] <defunct>`。`kill -9` 对它无效（它已经死了），杀掉父进程后由 init 回收。判据：能说明“僵尸不占 CPU 只占 PID，回收责任在父进程”，并知道真实代码应 `os.waitpid` 或 `subprocess.wait()`。

### 实验 B：周期抖动与被抢占

```python
import time, statistics
period, n = 0.01, 500
stamps, next_t = [], time.perf_counter()
for _ in range(n):
    next_t += period
    time.sleep(max(0.0, next_t - time.perf_counter()))
    stamps.append(time.perf_counter())
d = [(b - a - period) * 1e3 for a, b in zip(stamps, stamps[1:])]
print(f"mean={statistics.mean(d):.2f}ms max={max(d):.2f}ms p99={sorted(d)[int(len(d)*0.99)]:.2f}ms")
```

Windows：`python .\\period_test.py`；Linux：`python3 period_test.py`。空闲机器上 `mean` 约 0.1–0.5 ms、`max` 几毫秒；再开另一终端跑 `python3 -c "while True: pass"` 占满一核后重跑，`max` 明显变大（常见 10–50 ms）。判据：能解释 `sleep` 只保证“至少等这么久”、`perf_counter` 单调但与墙钟无关、以及实时循环为何要用绝对时间截止。

### 实验 C：GIL 验证

```python
import threading, time

def burn(n):
    x = 0
    for i in range(n):
        x += i * i

t0 = time.perf_counter(); burn(8_000_000)
print(f"serial {time.perf_counter()-t0:.3f}s")
ths = [threading.Thread(target=burn, args=(8_000_000,)) for _ in range(4)]
t0 = time.perf_counter()
[t.start() for t in ths]; [t.join() for t in ths]
print(f"4 threads {time.perf_counter()-t0:.3f}s")
```

预期：4 线程耗时接近单线程的 4 倍而不是 1 倍（甚至更慢），证明 CPU 密集多线程在 GIL 下无效；换 `multiprocessing.Pool(4)` 才接近单线程耗时。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 命令/计算 | 正常 | 异常 |
| --- | --- | --- | --- |
| 周期抖动 | $\max(\Delta t-T)$ | 实时线程 < 1 ms | > 5 ms 查抢占 |
| 上下文切换 | `vmstat 1` 的 `cs` 列 | 数千/秒 | 数十万/秒=锁竞争或线程过多 |
| 运行队列 | `vmstat` 的 `r` 列 | ≤ 核数 | 长期 > 2×核数=CPU 不足 |
| 换页 | `vmstat` 的 `si/so` | 0 | 非 0=内存不足 |
| 线程数 | `ls /proc/<pid>/task` | 与设计一致 | 持续增长=线程泄漏 |

### 8.2 故障树

```text
现象: 控制周期抖动大 / 节点响应慢
├─ CPU 不足: vmstat r 列 > 核数, top 里别的进程吃满
├─ 被高优先级任务抢占: chrt -p 显示 SCHED_OTHER; 有实时任务同核
├─ 锁竞争/阻塞调用: perf top 显示 futex; wchan 停在 mutex
├─ 内存压力换页: vmstat si/so 非 0; dmesg 有 oom
└─ 降频/温度墙: scaling_cur_freq 在掉
```

### 8.3 三个真实故障模式

**故障 1：节点 `Ctrl+C` 退不掉**。证据：`py-spy dump --pid <pid>`（Python）或 `gdb -p <pid> -batch -ex "thread apply all bt"` 显示主线程阻塞在 `recv`/`futex`；若为 `D` 状态看 `/proc/<pid>/stack`。根因：阻塞 I/O 无超时、回调里等永不满足的条件、executor 关闭顺序错误导致 join 死等。修法：阻塞调用一律带超时；`rclpy` 用 `spin_until_future_complete` 的 timeout；关闭时先 `destroy_node` 再 `shutdown`；第三方 SDK 用独立进程隔离。

**故障 2：几小时后被 `Killed`，无栈**。证据：退出码 137、`dmesg -T | grep -i oom`、cgroup `memory.events` 的 `oom` 计数递增。根因：无界队列/缓存增长（点云累积、字符串累积、figure 未关闭）或 `fork` 大进程触发 COW 翻倍。修法：队列设上限并统计丢弃数；`tracemalloc` 或 `memory_profiler` 定位增长点；容器设 `memory.max` 并采样 `memory.current`。

**故障 3：实时线程把系统锁死**。现象：设了 `SCHED_FIFO` 99 的节点一启动，SSH 卡住、桌面无响应。证据：该进程 100% CPU，普通任务抢不到 CPU 连 `kill` 都发不出。根因：实时线程里有死循环且不阻塞，`SCHED_FIFO` 不会主动让出。修法：优先级不超过 50；循环用 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`；保留 `sched_rt_runtime_us` 限流；先在 `taskset` 隔离的单核上试。

## 9. 常见误区

1. **“多线程能加速 Python 计算”**：GIL 决定 CPU 密集多线程无效甚至更慢。要并行用多进程，或把热点下沉到 C++/NumPy。
2. **“`sleep(0.01)` 就是 10 ms”**：它是最小等待时间，实际常 10.5 ms，还受计时粒度与定时器合并影响。控制循环应基于绝对时间累加。
3. **“`kill -9` 能杀一切”**：`D` 状态在等不可中断的内核操作、`Z` 状态已经死了，都杀不掉。先看状态再决定动作。
4. **“CPU 有空闲就不缺算力”**：单核跑满就是瓶颈，而 Python 单线程只能用一个核；`top` 显示 25% 可能是 1 核满、3 核闲。
5. **“实时优先级越高越好”**：高优先级实时任务会饿死日志、网络、文件回写线程，引发系统级故障。实时是“可预测”，不是“更快”。

## 10. 自测与面试

**题 1（概念）** 进程与线程的本质区别？为什么一个线程崩溃可能带走整个进程？

答：进程是资源分配单位（独立地址空间、fd 表、凭证），线程是调度单位（共享地址空间，独立栈与寄存器）。因为共享地址空间，一个线程的野指针可破坏其他线程的堆；一个线程触发 `SIGSEGV` 或调用 `exit()` 会终止整个进程（信号发给进程）。所以多线程的错误传播范围更大，隔离性要靠多进程获得。

**题 2（原理）** CFS 的 `vruntime` 为什么能实现公平？nice 改了什么？

答：每次调度选 `vruntime` 最小者，运行后按 `实际运行时间 × (NICE_0_WEIGHT / 权重)` 增加 `vruntime`。权重大的任务每跑 1 ms 只增加很少虚拟时间，因此更快再次被选中，获得更大份额；nice 改的正是这个权重，改变的是份额比例而非绝对时延。

**题 3（工程）** 100 Hz 控制节点在满载机器人上抖动严重，给三层方案，从便宜到贵。

答：① 不改架构：`taskset` 绑独立核、`chrt -f 40` 提实时优先级、循环用绝对时间 `clock_nanosleep(TIMER_ABSTIME)`，日志与 bag 录制降到 nice 10。② 改代码：阻塞 I/O 移出控制线程，控制线程只做“读共享快照 → 计算 → 写命令”，用无锁双缓冲交换，减少每周期分配。③ 改系统/硬件：`PREEMPT_RT` 内核、`isolcpus` 隔离、关掉同核中断与节能调频，必要时把控制环下沉到 MCU（见 [[05-嵌入式开发/00-嵌入式实时系统基础]]）。

**题 4（排障）** 节点跑 6 小时后 OOM 被杀，日志无异常，如何 30 分钟内定位？

答：① 确认是 OOM：`dmesg -T | grep -i oom`、退出码 137、cgroup `memory.events`。② 看曲线：每 10 s 采样 `memory.current`，判断线性增长（泄漏）还是阶跃（一次大分配）。③ 定位：Python 用 `tracemalloc` 快照对比（`snapshot.statistics('lineno')`），C++ 用 ASan/Valgrind。④ 查高频嫌疑：无界 `deque`/`list`、`cv2`/`matplotlib` 对象未释放、日志 handler 重复添加、`fork` 大进程、无淘汰的缓存字典。⑤ 加护栏：队列上限 + 丢弃计数 + RSS 报警。

**题 5（面试延伸）** 为什么容器里的 PID 1 需要特别处理？

答：PID 1 对未注册处理器的信号会忽略，并负责回收孤儿进程。若主进程是 shell 或不懂 `SIGTERM` 的程序，就会出现“`docker stop` 等 10 秒后强杀”和僵尸堆积。解法是用 `tini`/`dumb-init` 作 PID 1，或让主程序正确处理信号并 `wait` 子进程。

## 11. 关联

- 前置：[[03-编程与开发基础/01-Linux/Linux文件系统与权限]]（`/proc`、设备、fd）
- 前置：[[03-编程与开发基础/00-机器人软件工程基础]]（有界队列、背压、实时路径约定）
- 下游：[[03-编程与开发基础/03-C++/C++多线程与并发]]（`std::thread`、互斥量、内存序）
- 下游：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（线程栈、`perf`、`py-spy`）
- 协作：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]（采样 RSS、自动拉起进程）
- 测试：[[10-机器人测试与验证/03-性能测试/精度延迟与吞吐测试]]（端到端延迟与 CPU 占用）
- 跨模块：[[05-嵌入式开发/00-嵌入式实时系统基础]]（RTOS 与 Linux 实时性的分工）
- 跨模块：[[07-ROS与机器人仿真/00-ROS2系统教程]]（executor、回调组、线程模型）
- 跨模块：[[06-机器人控制与算法/01-控制理论/PID控制器]]（周期抖动如何进入控制输出）

## 12. 参考资料

- `man 7 sched`（调度策略与优先级语义），<https://man7.org/linux/man-pages/man7/sched.7.html>，访问日期 2026-12-03。
- `man 2 clone`、`man 7 pthreads`、`man 5 proc`；CPython GIL 词条见 <https://docs.python.org/3/glossary.html>，访问日期 2026-12-03。
- CFS 设计文档，<https://docs.kernel.org/scheduler/sched-design-CFS.html>，访问日期 2026-12-03。
- 实时调度组与 `sched_rt_runtime_us`，<https://docs.kernel.org/scheduler/sched-rt-group.html>，访问日期 2026-12-03。
- Liu & Layland, "Scheduling Algorithms for Multiprogramming in a Hard-Real-Time Environment", JACM 1973（速率单调判据）。
- 内核 `sched_latency_ns` 默认值随配置变化，以 `sysctl kernel.sched_latency_ns` 实测为准，待核实具体版本。
