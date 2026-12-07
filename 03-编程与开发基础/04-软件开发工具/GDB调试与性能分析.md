---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# GDB 调试与性能分析（GDB Debugging and Profiling）

> 程序崩了、跑慢了、数据错了：先用 GDB 弄清"死在哪、现场是什么"，再用 perf 弄清"时间花在哪"，最后才动手改代码。

## 1. 为什么需要它

- **崩溃现场只出现一次**。驱动节点跑 6 小时后段错误退出，日志最后一行是"开始解析第 1024 帧"，重启可能再等 6 小时。`printf` 在这种场景几乎无效：你不知道该打什么，也不知道崩的那一刻哪个指针为空。**core dump + GDB 事后分析**是唯一能保留现场的手段。
- **"慢"必须被量化**。同事说"加了滤波之后延迟变大"，于是有人优化滤波器系数，实际热点却在 `malloc` 与锁竞争。`perf record` 采 10 秒，火焰图直接告诉你 62% 时间花在 `memcpy`。**先测量，再优化**。
- **现场不能装 IDE**。工业现场、客户机器、容器里往往只有 SSH 和一个二进制。GDB 是命令行、可远程、可脚本化，`gdb -p <pid>` 直接挂到正在跑的进程，不必重启业务。
- **与日志的定位能力对比**：日志告诉你"发生了什么"（离散事件），GDB 告诉你"状态是什么"（完整内存与调用栈）。前者适合长期运行的系统，后者适合状态复杂的缺陷，二者互补，见 [[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]。

## 2. 前置知识与边界

**前置**：C++ 编译链接流程、目标文件与符号表，见 [[03-编程与开发基础/04-软件开发工具/CMake构建系统]]；栈/堆/静态区、指针与悬垂指针，见 [[03-编程与开发基础/03-C++/C++内存模型与指针]]；线程、互斥量、条件变量，见 [[03-编程与开发基础/03-C++/C++多线程与并发]]；进程、信号（`SIGSEGV`/`SIGABRT`）、`fork/exec`，见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]；shell 管道与重定向，见 [[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]。

**本文范围**：Linux 下的 C/C++（x86-64 或 ARM64）、GCC/Clang、`gdb` 10+、`perf`、`valgrind`。ROS2 的 C++ 节点同样适用（本质是普通进程）。

**不适用**：Windows 原生调试（用 WinDbg/Visual Studio）、Python 层性能（用 `cProfile`/`py-spy`）、GPU kernel（用 Nsight）。WSL2 下 `perf` 受内核限制，部分事件不可用，需在裸 Linux 或虚拟机上做。

## 3. 直观理解

- **调试符号是"地图"**。编译器把 `if (x > 0)` 变成一串机器码，DWARF 记录"地址 0x4011a6 → 源文件 42 行、变量 x 在栈偏移 -0x14"。`-g` 就是把地图塞进二进制；没有它，GDB 只给你地址和寄存器，等于看天书。
- **断点是"在指定地址插一条陷阱指令"**。GDB 把该地址首字节换成 `0xCC`（`int3`），程序跑到这里触发 `SIGTRAP`，控制权交给 GDB，继续时再换回原字节。所以断点有微小开销，热循环里下几百个断点会让程序慢得离谱——这就是"加了断点 bug 就不复现"的海森堡效应。
- **core dump 是"事故现场照片"**。进程收到致命信号时，内核把地址空间、寄存器、信号信息写进文件；`gdb ./prog core` 等于让程序"停在死前那一刻"，可以查看任意局部变量、`bt` 看调用栈。
- **perf 是"按固定频率拍 CPU 快照"**。每毫秒中断一次，记录当前指令地址与调用栈，10 秒就有上万张快照，统计哪条调用链出现最多就是热点。这是**采样**而非插桩，开销通常 1%–5%，可以跑在生产环境。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位/取值 |
|---|---|---|
| PC / SP / FP | 程序计数器、栈指针、帧指针 | 虚拟地址 |
| `bt` | 调用栈帧数 | 整数 |
| `-O0/-O2` | 优化级别 | 0–3 |
| `SIGSEGV` | 段错误信号 | 11 |
| `SIGABRT` | 中止信号（`assert`/`abort`） | 6 |
| samples | perf 采样点数 | 个 |
| IPC | 每周期指令数 = instructions/cycles | 无量纲 |

### 4.2 编译选项如何决定可调试性

| 选项 | 作用 | 调试影响 |
|---|---|---|
| `-g` | 生成 DWARF 调试信息 | 必需，否则无行号与变量名 |
| `-g3` | 额外包含宏定义 | 可 `macro expand` |
| `-O0` | 关闭优化 | 变量与源码一一对应，最易调试 |
| `-O2` | 常用优化 | 变量寄存器化、循环展开，`<optimized out>` 频发 |
| `-fno-omit-frame-pointer` | 保留帧指针 | perf 能正确展开调用栈（ARM64 尤其重要） |
| `-fsanitize=address` | AddressSanitizer | 越界/悬垂访问当场报错并给栈 |

**为什么 `-O2` 让调试变难**：优化允许编译器把变量完全放进寄存器、合并重复计算、重排语句，于是"源码第 42 行的 `x`"可能已不存在于内存。这不是 GDB 的错，是信息在编译时被丢弃。**工程做法**：调试用 `-O0 -g`，性能分析用 `-O2 -g -fno-omit-frame-pointer`，两者都保留符号。

### 4.3 崩溃时发生了什么

进程访问非法地址 → MMU 触发异常 → 内核判断无法修复 → 向进程发送 `SIGSEGV` → 若无处理器则终止，并按 `core_pattern` 决定是否写 core 文件。`ulimit -c` 控制 core 上限，`0` 表示不生成（很多发行版的默认值，**这是"找不到 core"的第一大原因**）。

典型地址空间（x86-64）：低地址 `0x0` 附近不可访问，往上依次是代码段、只读数据、堆（向上长）、栈（向下长），最高是内核空间。**物理意义**：解引用接近 `0x0` 的指针几乎必然 `SIGSEGV`；野指针则可能落在合法区间，不崩但悄悄破坏数据——这类 bug 比崩溃更难查，需要 ASan。

### 4.4 性能的量化关系

$$T=\frac{\text{指令数}\times\mathrm{CPI}}{f_{\text{CPU}}}+T_{\text{mem-stall}}+T_{\text{syscall}}+T_{\text{wait}}$$

**逐项**：指令数由算法与编译决定；CPI 由流水线、分支预测、缓存命中决定；$f_{\text{CPU}}$ 受降频/温度影响；$T_{\text{wait}}$ 是等锁、等 IO、等传感器。**结论**：优化指令数（换算法）收益通常最大，优化 CPI（缓存友好、少分支）次之；若 $T_{\text{wait}}$ 占主导，任何 CPU 优化都无效，要去看锁与 IO。

**Amdahl 定律**：占比 $p$ 的部分加速 $s$ 倍，整体加速比上界

$$S=\frac{1}{(1-p)+p/s}$$

**例**：$p=0.8$、$s=4$，则 $S=1/(0.2+0.2)=2.5$。**含义**：只优化局部，收益被未优化部分封顶，必须按 profile 排序从占比最大的开始。

## 5. 内部实现与数据流

```mermaid
flowchart LR
    A[源码 -O0 -g] --> B[可执行文件+DWARF]
    B --> C[崩溃] --> D[core 文件]
    D --> E[gdb: bt/frame/info locals]
    B --> F[perf record -g] --> G[perf.data]
    G --> H[perf report/火焰图]
    E --> I[定位根因]
    H --> J[定位热点]
    I --> K[修复+回归测试]
    J --> K
```

| 参数 | 作用 | 典型量级 | 调大影响 | 调小影响 |
|---|---|---|---|---|
| `ulimit -c` | core 上限 | `unlimited` | 大内存进程 core 可达数 GB | 0 则不生成，无法事后分析 |
| `perf -F` | 采样频率 | 99–999 Hz | 统计更准，开销上升 | 样本少，热点抖动 |
| perf `-g` | 记录调用栈 | 开 | 能看调用链，数据变大 | 只有平坦热点 |
| ASan 开销 | 内存检查 | 2–3 倍减速 | — | 关闭则漏检 |

## 6. 工程实现

### 6.1 可复现的示例程序

```cpp
// demo.cpp —— 含一个空指针崩溃 + 一个性能热点
#include <cstdio>
#include <cstring>
#include <vector>
struct Frame { int id; double data[64]; };

static double checksum(const std::vector<Frame>& fs) {
    double s = 0.0;
    for (const auto& f : fs)                 // 热点：逐元素累加
        for (int k = 0; k < 64; ++k) s += f.data[k] * 0.5;
    return s;
}
int main() {
    std::vector<Frame> fs(200000);
    for (size_t i = 0; i < fs.size(); ++i) {
        fs[i].id = static_cast<int>(i);
        std::memset(fs[i].data, 0, sizeof(fs[i].data));
        fs[i].data[0] = 1.0;
    }
    std::printf("checksum=%.3f\n", checksum(fs));
    Frame* bad = nullptr;                    // 故意的缺陷
    std::printf("id=%d\n", bad->id);         // 这里 SIGSEGV
    return 0;
}
```

**编译**：`g++ -O0 -g -o demo demo.cpp`（调试版）；`g++ -O2 -g -fno-omit-frame-pointer -o demo_opt demo.cpp`（性能版）。**关键行**：`bad->id` 对空指针解引用，读偏移 0 处的 4 字节，必然 `SIGSEGV`。

### 6.2 GDB 会话

```bash
ulimit -c unlimited      # 允许生成 core
./demo                   # 崩溃，产生 core（或 core.<pid>）
gdb ./demo core          # 事后分析
```

```gdb
(gdb) bt                 # 调用栈：崩在 main 的哪一行
(gdb) frame 0            # 切到崩溃帧
(gdb) info locals        # 局部变量 bad 应为 0x0
(gdb) p *bad             # Cannot access memory at address 0x0 -> 确认空指针
(gdb) info registers rip # 崩溃指令地址
```

实时调试：`gdb -q ./demo_opt`，然后 `break checksum`、`run`、`next`/`step`、`print fs.size()`、`break demo.cpp:20 if i==12345`（条件断点）、`watch fs[0].data[0]`（数据断点，依赖硬件观察点，最多 4 个）、`info threads`、`thread 3`、`thread apply all bt`。

**关键点**：条件断点是"命中后判断"，条件复杂时很慢；`thread apply all bt` 是查死锁的标准动作——看两个线程是否互相等待对方持有的锁。

### 6.3 perf 性能分析

```bash
perf record -F 999 -g -- ./demo_opt   # 采 10 秒左右，记录调用栈
perf report                           # 交互式：各函数占比，可展开调用链
perf stat -- ./demo_opt               # 汇总 cycles/instructions/IPC/cache-miss
perf script > out.perf && stackcollapse-perf.pl out.perf > out.folded
flamegraph.pl out.folded > flame.svg  # 需要 FlameGraph 脚本
```

**读 `perf stat`**：`instructions per cycle` $<1$ 多为内存瓶颈或分支预测失败，$>2$ 说明流水线利用率好；`cache-misses` 高 → 数据布局问题（结构体过大、随机访问），考虑 SoA 或分块；`context-switches` 高 → 锁竞争或频繁阻塞，去看线程模型而不是算法。

**读火焰图**：横轴是采样占比（越宽越热），纵轴是调用深度。找最宽的"平顶"——那是自身耗时最多的函数；不要盯着最深的塔尖。

### 6.4 内存问题

```bash
g++ -O0 -g -fsanitize=address -o demo_asan demo.cpp && ./demo_asan
valgrind --tool=memcheck --leak-check=full ./demo        # 慢 20–50 倍，但极准
valgrind --tool=massif ./demo && ms_print massif.out.*   # 堆内存随时间变化
```

ASan 在越界/悬垂访问**发生的瞬间**报错并给完整栈，比等崩溃再猜快得多；Valgrind 不需重编译，适合查未初始化读与泄漏。二者都改变内存布局，可能让 bug"消失"，此时回到 core dump 分析。

## 7. 实验（无硬件可复现）

**实验 A：core dump 事后定位**【仿真验证】按 6.1 编译运行，确认生成 core（`ls core*`），`gdb ./demo core` 后执行 `bt`、`frame 0`、`info locals`。预期 `bt` 显示 `#0 main () at demo.cpp:26`，`p bad` 输出 `(Frame *) 0x0`。判据：能说出"第 26 行对空指针解引用"并指出哪行赋值使它为 null。停止：`quit`，无残留进程。

**实验 B：热点定位与优化验证**【仿真验证】用 `perf stat` 分别跑 `-O0` 与 `-O2` 版本，记录 `task-clock`、`instructions`；再 `perf record -g` 看 `checksum` 占比。预期 `-O2` 后耗时下降 2–5 倍，`checksum` 自身占比仍 >50%。判据：能给出"优化前后耗时、IPC 变化、热点排名"三个数字，而不是"感觉快了"。

**实验 C：死锁现场**【仿真验证】两个线程各自 `lock(m1)` 后 `lock(m2)`（顺序相反），主线程 `sleep` 后 `gdb -p <pid>`，执行 `thread apply all bt`。判据：两个线程的栈都停在 `pthread_mutex_lock`，且持有的锁互为对方所需。这是理解"锁顺序约定"最直观的方式，线程模型见 [[03-编程与开发基础/03-C++/C++多线程与并发]]。

## 8. 测试与故障排查

| 指标 | 定义 | 正常区间 | 异常含义 |
|---|---|---|---|
| 崩溃可定位率 | 有符号栈的崩溃数/总崩溃数 | 100% | 缺 `-g`、core 未开 |
| 热点集中度 | Top1 函数自身占比 | 优化前常 >30% | <5% 说明瓶颈分散或采样不足 |
| IPC | instructions/cycles | 1.0–3.0（桌面 CPU） | <0.5 多为内存/分支瓶颈 |
| 上下文切换 | `context-switches`/秒 | 控制线程应接近 0 | 高则锁竞争或阻塞调用 |
| 内存增长 | RSS 随时间斜率 | 稳态接近 0 | 持续上升即泄漏 |

**故障 1：core 文件不生成。** 层次：系统配置。证据：`ulimit -c` 为 0，或 `core_pattern` 是管道（`|/usr/share/apport/...`）。验证：`ulimit -c unlimited` 重跑；容器需 `--ulimit core=...`；`systemd` 服务默认 `LimitCORE=0`，需在 unit 里显式设置；再确认工作目录可写、磁盘未满。
**故障 2：GDB 里变量显示 `<optimized out>`。** 层次：编译选项。证据：二进制是 `-O2` 编的。验证：换 `-O0 -g` 重编，或把关键状态放进结构体在崩溃前 dump。不要为了调试把整个项目降到 `-O0` 后忘记改回——那会让性能数据完全失真。
**故障 3：`perf record` 报 `Permission denied` 或采样为空。** 层次：权限/内核。证据：`/proc/sys/kernel/perf_event_paranoid > 2`，或跑在受限容器/WSL2。验证：`sudo sysctl kernel.perf_event_paranoid=1`，或改用软件事件 `perf stat -e task-clock`；容器需 `--cap-add SYS_ADMIN`。都不行则退化为 `gprof`（`-pg` 重编）或 `clock_gettime` 手动打点。
**故障 4：加断点后 bug 不复现（Heisenbug）。** 层次：时序。证据：去断点必现、加断点消失。验证：改用 `perf record` 或低扰动日志，用条件断点减少命中次数；多线程竞争用 `thread apply all bt` 与 `watch` 定位临界区，而不是单步。根因往往是断点让某线程变慢、竞争窗口消失。
**故障 5：火焰图全是 `[unknown]`。** 层次：符号。证据：二进制被 `strip`，或第三方库无调试符号。验证：`file ./demo_opt` 看是否 stripped，`nm -C ./demo_opt | head` 看有无符号。修复：编译加 `-g`、不要 strip；系统库装 `-dbgsym`；ARM 上还需 `-fno-omit-frame-pointer`，否则栈展开失败。

## 9. 常见误区

1. **"调试版和发布版可以随便切换"**。错。优化级别、断言开关、内存布局都不同，很多 bug 只在发布版出现（未初始化变量在 `-O0` 恰好为 0）。应保留 `RelWithDebInfo`（`-O2 -g`）专门用于线上问题复现。
2. **"GDB 只能抓崩溃"**。错。它还能 `call` 调函数改状态、`set var` 改值验证假设、`generate-core-file` 主动存现场、`gdb -p` 活体解剖、用 Python 脚本批量分析。这些在定位"逻辑对但状态错"的问题时非常有效。
3. **"优化就是改算法，profiling 浪费时间"**。错。Amdahl 定律说明不测量就不知 $p$，很可能花一周优化了占比 3% 的模块，而一次 `perf record` 只要 30 秒。
4. **"火焰图越深越慢"**。错。纵轴只是调用深度，宽度才是耗时；深递归可能只占 1%，平坦的 `memcpy` 可能占 50%。
5. **"加 `-g` 会让程序变慢"**。错。`-g` 只增加文件体积（调试信息不加载进内存），不影响运行速度；真正影响速度的是 `-O0`。所以"要快就去掉 -g"是错误取舍，应保留 `-g`、提高 `-O`。
6. **"多线程崩溃看一个线程的栈就够"**。错。死锁与数据竞争必须 `thread apply all bt` 看全部线程，单线程的栈看不出"它在等谁"。

## 10. 自测与面试

**题 1（概念）**：`-g` 和 `-O0` 分别解决什么问题？只加其中一个会怎样？
**解析**：`-g` 生成 DWARF，解决"地址→源码行/变量名"的映射；`-O0` 关闭优化，解决"源码变量与机器状态一一对应"。只加 `-g`：有函数名和行号，但变量常显示 `<optimized out>`，单步跳转混乱。只加 `-O0`：能精确单步，但只有地址与寄存器，没有源文件名和变量名，等于汇编级调试。二者配合才是可用的调试构建。

**题 2（原理）**：为什么 `perf` 采样频率不能无限提高？
**解析**：每次采样都是一次计数器溢出中断，内核要保存现场、展开调用栈、写环形缓冲区；频率越高，中断开销与缓存污染越严重，测量本身显著改变被测对象（观察者效应）。99–999 Hz 已足够：10 秒有上千样本，占比统计误差约 $1/\sqrt{n}$。要精确到指令级应改用 `perf stat` 计数模式或硬件断点。

**题 3（工程）**：一个 ROS2 C++ 节点 CPU 占用 300%（多核）但端到端延迟仍超标，怎么分析？
**解析**：先分清"忙"与"等"。① `perf stat` 看 IPC 与 context-switches：IPC 低且 cache-miss 高 → 计算/内存瓶颈；context-switches 高 → 锁或阻塞。② `perf record -g` 看热点在业务代码还是 `malloc`/`memcpy`/序列化。③ 300% 说明至少 3 个线程在跑，用 `thread apply all bt` 或 `perf report --sort comm,tid` 看是哪些线程。④ 延迟超但 CPU 忙，常见是忙等或在回调里做重活导致消息排队，应减小单次回调工作量、拆分线程或改零拷贝。⑤ 最后才优化算法。延迟分解方法见 [[10-机器人测试与验证/03-性能测试/精度延迟与吞吐测试]]。

**题 4（排障）**：现场偶发崩溃，`ulimit -c` 显示 unlimited 却找不到 core，为什么？给排查顺序。
**解析**：按概率：① `core_pattern` 是管道，core 被崩溃报告器接管，去 `/var/crash` 找；② 进程工作目录不可写（只读根文件系统）；③ 容器内 `ulimit` 是宿主配置，`docker run` 未传 `--ulimit core=unlimited`；④ `systemd` 服务默认 `LimitCORE=0`；⑤ 磁盘满或 core 超过剩余空间。验证顺序：`cat /proc/sys/kernel/core_pattern` → 目标目录 `touch` 测可写 → 查 unit 的 `LimitCORE` → `df -h`。确实拿不到 core 时，退化为 `gdb -p` 挂活进程 + 日志 + ASan 构建。

## 11. 关联

- 前置：[[03-编程与开发基础/03-C++/C++内存模型与指针]]（空指针/悬垂指针为何崩）、[[03-编程与开发基础/03-C++/C++多线程与并发]]（死锁与数据竞争）、[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（把 `-g`/`-O2`/sanitize 配进构建类型）、[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（信号、进程状态、`core_pattern`）。
- 下游：[[03-编程与开发基础/05-计算机基础/数据结构与算法基础]]（选择合适容器以减少热点）、[[10-机器人测试与验证/04-稳定性与可靠性/长时间稳定性与可靠性测试]]（内存泄漏与老化测试）。
- 跨模块：[[07-ROS与机器人仿真/03-ROS2开发/rclcpp节点开发实践]]（调试真实节点）、[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]（用 bag 复现崩溃前输入）、[[05-嵌入式开发/01-嵌入式基础/RTOS任务调度与实时性]]（嵌入式侧调度与延迟对照）。
- 协作：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]（批量跑 gdb/perf 并汇总）、[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（把崩溃用例固化成回归测试）。
- 测试：[[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]（分层假设法与二分法）、[[10-机器人测试与验证/03-性能测试/精度延迟与吞吐测试]]（延迟指标定义）。

## 12. 参考资料

- GDB 官方文档：https://sourceware.org/gdb/current/onlinedocs/gdb/ ；perf 官方 wiki：https://perf.wiki.kernel.org/ （访问日期 2026-12-03）。
- Brendan Gregg, *Flame Graphs*：https://www.brendangregg.com/flamegraphs.html （访问日期 2026-12-03）。
- AddressSanitizer 文档：https://clang.llvm.org/docs/AddressSanitizer.html （访问日期 2026-12-03）。
- Valgrind 手册：https://valgrind.org/docs/manual/manual.html （访问日期 2026-12-03）。
- `core_pattern` 与 systemd `LimitCORE` 的默认值随发行版与版本不同，以目标系统 `man 5 core`、`man 5 systemd.exec` 为准（具体默认值待核实）。
