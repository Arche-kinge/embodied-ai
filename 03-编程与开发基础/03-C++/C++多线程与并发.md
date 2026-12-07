---
type: knowledge
domain: 03-编程与开发基础
level: advanced
status: active
updated: 2026-12-03
---

# C++ 多线程与并发（Multithreading & Concurrency）

> 让感知、规划、控制线程安全共享数据，并让 1 kHz 控制循环不被锁与调度抖动毁掉。

## 1. 为什么需要它

机器人软件天然并发：雷达线程收包，代价地图线程更新，控制线程定周期跑，导航动作在 `rclcpp` 执行器线程回调。两个线程碰到同一块数据，就有四类事故：

- **数据竞争**：控制线程读 `pose_` 时定位线程在写，读到 x 新、y 旧的“撕裂”位姿，机器人斜着走。
- **丢唤醒**：消费者还没 `wait`，生产者的 `notify` 已经发完，消费者永久阻塞——表现为“启动偶尔卡死，重启就好”。
- **死锁**：A 持 `mutex1` 等 `mutex2`，B 持 `mutex2` 等 `mutex1`，双双不返回，看门狗急停。
- **优先级反转**：高优先级控制线程等一把被日志线程持有的锁，中优先级线程抢占 CPU，周期从 1 ms 抖到 50 ms。

更麻烦的是**不可复现**：同一份代码 4 核工控机跑一周没事，8 核机器十分钟崩一次。所以并发正确性不能靠“跑跑看”，要靠设计约束 + 工具检测（TSan、压力测试、看门狗）。

## 2. 前置知识与边界

- 线程/进程、CFS、优先级：见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 对象生命周期与 `lock_guard` 的所有权语义：见 [[03-编程与开发基础/03-C++/C++面向对象与RAII]]。
- 栈/堆与对象销毁顺序：见 [[03-编程与开发基础/03-C++/C++内存模型与指针]]。
- 控制周期的实时预算：见 [[06-机器人控制与算法/02-运动控制/电机三环控制]]。

**覆盖**：`thread`、`mutex`、`condition_variable`、`atomic`、内存序入门、死锁、生产者消费者队列、实时线程与控制线程设计。**不覆盖**：无锁数据结构完整设计、协程、GPU 并发、分布式一致性。以 **C++17** 与 GCC 11+/Linux 为准；Windows 接口一致，但实时调度 API 不同。

## 3. 直观理解

| 机制 | 类比 | 关键点 |
| --- | --- | --- |
| `mutex` | 厕所钥匙只有一把 | 拿到才能进，出来必须还；忘了还就是死锁 |
| `condition_variable` | 门铃 + 牌子 | 没货在门口等，到货按铃；**先看牌子再等**，否则错过铃声 |
| `atomic` | 不可分割的操作 | 读-改-写一步完成，别人看不到中间态 |

为什么 `wait` 必须带谓词：

错误写法 `if (q.empty()) cv.wait(lk);` 只查一次；正确写法 `cv.wait(lk, [&]{ return !q.empty() || closed_; });` 每次醒来重新检查。

`wait` 内部做三件事：释放锁 → 阻塞 → 被唤醒后重新加锁。谓词版等价于 `while (!pred()) wait(lk);`，同时解决**虚假唤醒**（系统允许无通知返回）和**丢唤醒**（通知早于等待，条件已为真，谓词立刻通过）。

一次无竞争 `mutex` 加解锁约 20–50 ns；有竞争时进入内核睡眠再唤醒约 1–10 μs。1 kHz 周期是 1000 μs，**一次 10 μs 的锁等待就吃掉 1% 预算**，所以临界区只放赋值，不放计算和 I/O。

## 4. 原理与数学

### 4.1 数据竞争与 happens-before

数据竞争：两线程访问同一内存位置、至少一个写、且无同步关系，属未定义行为（UB）。C++ 用 happens-before 定义可见性：A happens-before B 则 A 的写对 B 可见。建立方式：同线程程序顺序、`mutex` 的 unlock→lock、`atomic` 的 release 写→acquire 读、`thread::join()`。

| 符号 | 含义 | 单位/典型值 |
| --- | --- | --- |
| $T_s$ | 控制周期 | ms（1 kHz → 1 ms） |
| $J$ | 周期抖动（实际间隔 − 标称） | μs/ms |
| $W$ | 临界区等待时间 | μs |

实时判据：$W + C_{exec} \le T_s$（$C_{exec}$ 为本周期计算时间）。不满足就丢拍（overrun），$J$ 出现整数倍周期尖峰。

### 4.2 内存序

| 内存序 | 语义 | 代价 | 用途 |
| --- | --- | --- | --- |
| `relaxed` | 只保证原子性 | 最低 | 计数器、统计量 |
| `acquire` | 后续读写不能上移 | 低 | 读“就绪标志”后读数据 |
| `release` | 之前读写不能下移 | 低 | 写完数据再置“就绪标志” |

入门原则：**默认 `seq_cst`，确有瓶颈再降级**；降级必须有 acquire/release 配对，否则只是把 UB 换成偶发错乱。

### 4.3 死锁四条件与优先级反转

| 条件 | 含义 | 破坏手段 |
| --- | --- | --- |
| 互斥 | 资源一次只能一个持有 | 用消息传递/不可变快照替代共享 |
| 持有并等待 | 拿着 A 等 B | 一次性申请（`std::scoped_lock(a, b)`） |
| 循环等待 | A 等 B、B 等 A | **全局固定加锁顺序**（最实用） |

优先级反转：低优先级 L 持锁，高优先级 H 等锁，中优先级 M 抢占 L，H 被无限延迟。对策：① 优先级继承（`PTHREAD_PRIO_INHERIT`）；② 优先级天花板；③ 控制线程只读原子快照，不参与锁竞争。Linux 下 `SCHED_OTHER` 没有优先级继承，实时性无法保证，需 `SCHED_FIFO` + PI 互斥量。

## 5. 内部实现与数据流

```mermaid
sequenceDiagram
    participant P as 生产者(雷达回调)
    participant C as 消费者(控制循环)
    P->>Q: push(scan) 加锁入队 notify_one
    C->>Q: pop() 加锁, 空则 wait
    P->>Q: close()
    Q-->>C: 谓词为真, pop 返回 false
```

| 参数 | 作用 | 典型量级 | 调大/调小的影响 |
| --- | --- | --- | --- |
| 队列容量 `cap` | 吸收突发、形成背压 | 2–10（1 kHz）；100–1000（低频） | 太小丢帧/阻塞生产者；太大延迟与内存上涨 |

## 6. 工程实现

```cpp
// queue_demo.cpp — g++ -std=c++17 -Wall -Wextra -O2 -pthread queue_demo.cpp -o queue_demo
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <queue>
#include <thread>
template <typename T>
class BlockingQueue {
public:
    explicit BlockingQueue(std::size_t cap) : cap_(cap) {}
    bool push(T v) {
        std::unique_lock<std::mutex> lk(m_);                          // ①
        not_full_.wait(lk, [this] { return q_.size() < cap_ || closed_; });  // ②
        if (closed_) return false;                                    // ③
        q_.push(std::move(v));
        not_empty_.notify_one();                                      // ④
        return true;
    }
    bool pop(T& out) {
        std::unique_lock<std::mutex> lk(m_);
        not_empty_.wait(lk, [this] { return !q_.empty() || closed_; });
        if (q_.empty()) return false;                                 // ⑤
        out = std::move(q_.front());
        q_.pop();
        not_full_.notify_one();
        return true;
    }
    void close() {
        { std::lock_guard<std::mutex> lk(m_); closed_ = true; }       // ⑥
        not_empty_.notify_all();                                      // ⑦
        not_full_.notify_all();
    }
private:
    std::mutex m_;
    std::condition_variable not_empty_, not_full_;
    std::queue<T> q_;
    std::size_t cap_;
    bool closed_{false};
};
int main() {
    BlockingQueue<int> q(2);                                          // 容量 2, 制造背压
    std::atomic<int> sum{0};
    std::thread consumer([&] {
        int v = 0;
        while (q.pop(v)) {
            sum.fetch_add(v, std::memory_order_relaxed);              // ⑧
            std::printf("[cons] %d\n", v);
        }
        std::printf("[cons] done sum=%d\n", sum.load());
    });
    for (int i = 1; i <= 5; ++i) {
        std::printf("[prod] %d\n", i);
        q.push(i);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    q.close();                                                        // ⑨
    consumer.join();                                                  // ⑩
    std::printf("[main] total=%d\n", sum.load());
    return 0;
}
```

关键语句：

- ① 用 `unique_lock` 而非 `lock_guard`：`wait` 需要在等待期间解锁/重新加锁，只有 `unique_lock` 支持。
- ② `wait(lk, pred)` 是防丢唤醒与虚假唤醒的唯一正确写法；谓词必须在持锁状态求值。
- ④ 先改数据再通知，且通知依赖的数据已更新；`notify_one` 放锁外也可，但顺序不能反。
- ⑥ 花括号缩小临界区，避免 `notify_all` 时仍持锁造成“惊群”。
- ⑦ 关闭是终止事件，必须 `notify_all`，否则其他消费者永远睡着。
- ⑨ 没有 `close()`，`pop` 会永远等——这是“节点关不掉”的头号原因。

```powershell
# Windows (MinGW-w64)
g++ -std=c++17 -Wall -Wextra -O2 -pthread queue_demo.cpp -o queue_demo.exe; .\queue_demo.exe
```

```bash
# Linux (Ubuntu 22.04)
g++ -std=c++17 -Wall -Wextra -O2 -pthread queue_demo.cpp -o queue_demo && ./queue_demo
```

预期输出（实测；prod/cons 相对顺序由调度决定，内容与最后两行确定）：

```text
[prod] 1
[cons] 1
[prod] 2
[cons] 2
...            (3、4 同理)
[prod] 5
[cons] 5
[cons] done sum=15
[main] total=15
```

判据：`sum` 必须等于 15（1+2+3+4+5），进程 1 s 内正常退出。卡住不退出，99% 是缺 `close()` 或 `join()` 前还有线程在 `wait`。

**实时线程设置（Linux）**：控制线程用 `pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp)`（`sp.sched_priority` 取 1–99），再用 `mlockall(MCL_CURRENT | MCL_FUTURE)` 锁页避免缺页抖动；需 root 或 `CAP_SYS_NICE`。被拒绝时打印 `Operation not permitted`，应记录并降级到 `SCHED_OTHER` 同时监控抖动，而不是假装实时。**不要**给所有线程设 `SCHED_FIFO`，一个死循环就能锁死整机。

机器人中的落地：雷达回调只做“解码 + 入队”，控制线程读 `shared_ptr<const Scan>` 不可变快照（天然免锁）；增益用 `std::atomic<double>` 热更新；状态用互斥量保护的小结构体，读方拷出临界区再算；关停顺序为 `close()` → join 生产者 → join 消费者 → 释放硬件。

## 7. 实验（无硬件可复现）

**类型**：【仿真验证】，多核 CPU 即可。

### 7.1 实验：数据竞争的可观测后果

```cpp
// race_demo.cpp
#include <atomic>
#include <cstdio>
#include <thread>
#include <vector>
int main() {
    constexpr int kT = 4, kN = 1000000;
    long long plain = 0; std::atomic<long long> atom{0};
    std::vector<std::thread> ts;
    for (int t = 0; t < kT; ++t) ts.emplace_back([&] {
        for (int i = 0; i < kN; ++i) { ++plain; atom.fetch_add(1, std::memory_order_relaxed); }
    });
    for (auto& t : ts) t.join();
    std::printf("plain=%lld expected=%d\n", plain, kT * kN);
    std::printf("atomic=%lld expected=%d\n", atom.load(), kT * kN);
}
```

实测输出（同机连跑三次，每次不同）：

```text
plain=2290150 expected=4000000
atomic=4000000 expected=4000000
```

（三次运行的 `plain` 分别是 2290150、3612394、1921509，`atomic` 恒为 4000000。）判据：`plain` 每次不同且小于 4000000（`++` 的读-改-写被交错）；`atomic` 恒等于 4000000。**错误结果不确定、正确结果必须确定**，这是并发 bug 的判别特征。

## 8. 测试与故障排查

| 指标 | 测量方法 | 正常 | 异常 |
| --- | --- | --- | --- |
| 周期抖动 $J$ | 相邻回调时间戳差 | P99 < 20% $T_s$ | 出现 2×/3× 周期尖峰 = overrun |
| 队列深度 $D$ | 定时打印 `q_.size()` | 有界且回落 | 单调上涨 = 消费慢或锁竞争 |

```text
现象: 抖动大 / 关不掉 / 偶发卡死
├─ 数据竞争: 共享变量无同步 → TSan 报告; 修法: 原子/加锁/不可变快照
├─ 丢唤醒: wait 无谓词或 notify 先于改数据 → 卡死; 修法: 谓词 wait + 持锁改数据
├─ 死锁: 两把锁交叉 → gdb 见两线程停在 lock; 修法: 固定顺序 / scoped_lock
└─ 未 join: 线程析构 → terminate; 修法: RAII 线程包装 + 明确关停顺序
```

**故障 1：关闭时永久阻塞**。现象：`Ctrl+C` 后进程不退出，只能 `kill -9`。证据：`gdb -p <pid>` + `thread apply all bt`，工作线程停在 `pthread_cond_wait`，主线程停在 `join`。根因：`pop` 用无谓词 `if` 等待，且关闭时没 `close()`。修法：谓词等待 + `close()` 里 `notify_all`。

**故障 2：两把锁交叉死锁**。现象：运行几分钟后全部线程停住、CPU 0%、看门狗急停。证据：gdb 中线程 A 持有 `mutex_A` 停在 `mutex_B`，B 相反。修法：`std::scoped_lock lk(a, b);`（C++17 死锁避免算法）或全局固定顺序。

**故障 3：优先级反转导致 20 ms 抖动**。现象：1 ms 周期，每 2–3 s 出现 20 ms 尖峰，尖峰前刚写日志。证据：`perf sched` 显示控制线程被 `SCHED_OTHER` 日志线程抢占，`/proc/<tid>/status` 的 `voluntary_ctxt_switches` 激增。修法：控制线程 `SCHED_FIFO` + PI 互斥量；日志改无锁环形缓冲，由低优先级线程落盘。

## 9. 常见误区

1. **“加了 `atomic` 就没并发问题”**：`atomic` 只保证单变量原子性与可见性；两个 `atomic<double>` 的 x、y 仍可能读到不匹配的组合，多变量一致性要靠锁或不可变快照。
2. **“`volatile` 能当同步”**：它只阻止编译器优化读写，不提供原子性与内存屏障，多线程下不能替代 `atomic`。
3. **“锁越少越好，干脆不加”**：无同步的共享写是 UB，优化器可能把变量提到寄存器，表现为“逻辑对结果错”。要么同步，要么不共享。
4. **“`notify_one` 一定够”**：多消费者共享队列时，被唤醒的线程可能又睡回去，其他线程永不被唤醒；关闭语义必须 `notify_all`。

## 10. 自测与面试

**题 1（概念）** 数据竞争和竞态条件是一回事吗？
答：不是。数据竞争是**内存层面**定义：两线程访问同一内存、至少一个写、无同步，属 UB。竞态条件是**逻辑层面**定义：结果依赖事件顺序，即使全加锁也可能存在（如“查余额再扣款”中间被插入一笔）。数据竞争一定危险；竞态条件要靠设计（原子操作、事务、单线程化）消除。
**题 2（原理）** 为什么 `wait` 必须传谓词？只用 `if` 会怎样？
答：`wait` 可能虚假唤醒（无通知返回），通知也可能发生在进入 `wait` 之前（丢唤醒）。`if` 只查一次，醒来后不再验证就继续执行，会在队列仍空时访问 `front()`，或关闭后继续循环。谓词版内部是 `while (!pred()) wait(lk);`，两种情形都正确；且谓词必须在持锁状态求值，否则检查与等待之间仍有窗口。
**题 3（工程）** 控制线程 1 kHz 读位姿，定位线程 10 Hz 写位姿。给两种不加锁方案并比较。
答：方案 A——**不可变快照**：定位线程构造 `shared_ptr<const Pose>` 并用 `atomic_store` 发布（C++20 可用 `atomic<shared_ptr>`），控制线程每周期 `load`。读侧近零开销、无阻塞；缺点是每次更新一次分配，10 Hz 完全可接受。方案 B——**seqlock**：`atomic<uint32_t> seq`，写者 `seq++`（奇）→ 写数据 → `seq++`（偶）；读者读 seq、读数据、再读 seq，不一致重试。零分配，但数据需 `atomic`/fence 防重排，写者可能让读者饿死。10 Hz 写、1 kHz 读，方案 A 更简单可靠。
**题 4（排障）** 节点运行 10 分钟后无响应，`top` 显示 CPU 0%，日志停止。排查步骤？
答：① `gdb -p <pid>` → `thread apply all bt`，看是否停在 `pthread_cond_wait`/`pthread_mutex_lock`；② 全停在锁上则区分死锁（互相持有）与丢唤醒（无人 notify）；③ 查关停路径、`close()` 是否调用、`wait` 是否带谓词；④ `perf lock` 或 `strace -f -p <pid>` 观察 futex；⑤ 复现时用 TSan/helgrind 跑压力测试；⑥ 修复后加“看门狗 + 心跳计数”，心跳停 3 个周期即记录并重启节点。

## 11. 关联

- 前置：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（CFS、`SCHED_FIFO`、上下文切换）
- 前置：[[03-编程与开发基础/03-C++/C++面向对象与RAII]]（`lock_guard`/`unique_lock` 的 RAII 语义）
- 前置：[[03-编程与开发基础/03-C++/C++内存模型与指针]]（共享对象生命周期与析构顺序）
- 下游：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（多线程栈回溯、`perf` 找锁竞争）
- 测试：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（并发代码的确定性测试与压力测试）
- 协作：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（`Threads::Threads` 与 sanitizer 开关）
- 跨模块：[[07-ROS与机器人仿真/01-ROS2基础/节点生命周期与执行器]]（单/多线程执行器与回调组）

## 12. 参考资料

- cppreference: "Concurrency support library"，<https://en.cppreference.com/w/cpp/thread>，访问日期 2026-12-03。
- Williams, A. *C++ Concurrency in Action*, 2nd ed., Manning, 2019（页码以所购版本为准）。
- Linux man-pages: `pthread_setschedparam(3)`、`pthread_mutexattr_setprotocol(3)`、`sched(7)`，<https://man7.org/linux/man-pages/>，访问日期 2026-12-03。
- 实测数值来自 4 线程 × 10⁶ 次自增、GCC 16.2.0、Windows 11；不同机器数值不同，判据是“普通变量 < 期望值、原子变量 = 期望值”。
