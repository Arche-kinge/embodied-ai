---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# C++ 面向对象与 RAII（Object-Oriented Programming & Resource Acquisition Is Initialization）

> 把“打开的文件、占用的锁、申请的内存”绑到对象生命周期上：构造时获取、析构时释放，让异常和提前 `return` 也无法泄漏。

## 1. 为什么需要它

机器人节点的 C++ 代码里，最贵的 bug 往往不是算错，而是**资源没还**：

- 雷达驱动打开 `/dev/ttyUSB0` 后标定失败抛异常，fd 没关；重启上千次后 `open` 报 `Too many open files`，只能重启整机。
- 控制循环里 `lock()` 之后一条 `return` 提前退出，锁再没解开，第二个线程永久阻塞，机器人停在原地。
- 基类 `Sensor` 没写虚析构，`delete base_ptr` 只调基类析构，派生类 `close()` 从未执行，串口一直被占用。
- 手写拷贝构造做浅拷贝，两个对象析构同一指针，进程 `double free or corruption` 直接退出。

共同点是：**释放依赖“人记得写”，而不是“语言强制”**。RAII 把释放交给析构函数，而析构函数在作用域退出、异常栈展开、容器销毁时**一定会被调用**（`std::exit`、`abort` 等进程级终止除外）。这就是 C++ 与 Python 的关键差异：Python 靠引用计数 + GC，C++ 靠**确定性的作用域**。

## 2. 前置知识与边界

- 栈/堆、对象生命周期、悬垂指针：见 [[03-编程与开发基础/03-C++/C++内存模型与指针]]。
- 进程资源上限（`ulimit -n`、线程栈）：见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 类、继承、虚函数语法；Python 的 `with` 可作对照，见 [[03-编程与开发基础/02-Python/Python面向对象与工程结构]]。

**覆盖**：构造/析构、拷贝与移动、RAII、多态与虚析构、`const` 正确性、异常安全、驱动接口设计。
**不覆盖**：模板元编程、C++20 concepts、自定义分配器、ABI、多线程同步本身（见 [[03-编程与开发基础/03-C++/C++多线程与并发]]）。以 **C++17**、GCC 11+ 为准。

## 3. 直观理解

| 机制 | 类比 | 关键点 |
| --- | --- | --- |
| 构造函数 | 入住拿房卡 | 对象存在即资源已获取，不存在“半初始化” |
| 析构函数 | 退房交房卡 | 无论正常退房还是火警（异常），都要交回 |
| `= delete` 拷贝 | 房卡不能复制 | 独占资源被复制就会双重释放 |

```cpp
{
    std::lock_guard<std::mutex> lk(m);   // 构造: lock()
    do_work();                            // 可能抛异常
}                                         // 析构: unlock(), 一定执行
```

## 4. 原理与数学

### 4.1 对象四阶段与不变量

对象一生：分配存储 → 构造（成员按声明顺序、基类先于派生）→ 使用 → 析构（顺序严格相反）。栈展开时编译器按异常表（`.eh_frame`）为每个已构造完成的对象生成析构调用，不是“运行时碰运气”。

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $N_{acq}$ | 资源获取次数（构造/`open`） | 次 |
| $N_{rel}$ | 资源释放次数（析构/`close`） | 次 |
| $L$ | 活跃资源数（泄漏量） | 个 |

不变量 $L = N_{acq} - N_{rel}$。RAII 要求每个作用域退出时 $\Delta L = 0$；若某路径 $\Delta L > 0$，$L$ 单调增长直到触碰系统上限。

### 4.2 拷贝与移动

| 操作 | 做了什么 | 代价 | 适用 |
| --- | --- | --- | --- |
| 拷贝构造 `T(const T&)` | 深拷贝所有拥有型成员 | $O(n)$ + 新分配 | 小结构、消息 |
| 移动构造 `T(T&&) noexcept` | 偷指针/句柄，源对象置空 | $O(1)$ | 点云、图像等大缓冲 |
| 拷贝赋值 | 释放旧资源再拷贝，需处理自赋值 | $O(n)$ | 值语义对象 |
| 移动赋值 | 释放旧资源再偷 | $O(1)$ | 容器扩容、函数返回 |

**五法则**：自定义了析构、拷贝构造、拷贝赋值、移动构造、移动赋值之一，通常五个都要考虑。**零法则**更常用：让成员自己管资源（`string`/`vector`/`unique_ptr`），一个都不写，编译器生成的版本就正确。本文用零法则 + 显式 `= delete`。

### 4.3 为什么基类析构必须 virtual

`delete p`（`p` 静态类型 `Sensor*`）分两步：调析构、释放内存。若 `~Sensor()` 非虚，编译器按静态类型只调 `Sensor::~Sensor()`，派生类成员（`std::string dev_`、fd）不析构，标准 [expr.delete] 规定这是未定义行为。

```cpp
class Sensor { public: virtual ~Sensor() = default; };  // 对
class Sensor { public: ~Sensor() {} };                   // 错: 派生析构不执行
```

含虚函数的对象头部有隐藏 `vptr`（x86-64 为 8 字节）指向 vtable，`p->close()` 编译为“取 vptr → 取第 k 槽 → 间接调用”。`final` 类可不写虚析构，接口基类必须写。

异常安全分三档：基本保证（不泄漏、仍可析构）、强保证（失败回滚，copy-and-swap）、不抛保证（`noexcept`）。`vector::push_back` 提供强保证：先在新缓冲区构造，全成功才交换指针；因此它要求移动构造 `noexcept`，否则只能用拷贝回滚。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A["make_unique&lt;LidarDriver&gt;"] --> B["operator new 分配存储"]
    B --> C["构造: open()"]
    C --> D{"标定成功?"}
    D -- 否 --> E["抛异常: 成员逆序析构, 存储释放"]
    D -- 是 --> F["返回 unique_ptr"]
    F --> G["作用域退出 / 异常展开"]
    G --> H["~LidarDriver: close()"]
    H --> I["~unique_ptr: operator delete"]
```

| 设计点 | 作用 | 典型做法 | 代价/风险 |
| --- | --- | --- | --- |
| 构造中获取 | 杜绝半初始化对象 | `explicit LidarDriver(dev, baud)` 内 `open()` | 构造抛异常须清理已获取部分 |
| 析构中释放 | 任何路径都释放 | `~LidarDriver() { close(); }` | 析构不得抛（否则 `terminate`） |
| 禁止拷贝 | 硬件句柄独占 | 拷贝 `= delete`，另写 `noexcept` 移动 | 需要移动语义时别漏写 |

## 6. 工程实现

抽象接口 `Sensor` + RAII 实现 `LidarDriver` + 工厂函数。重点看三处：构造即打开、析构即关闭、抛异常后谁清理。

```cpp
// driver_demo.cpp — g++ -std=c++17 -Wall -Wextra -O2 driver_demo.cpp -o driver_demo
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

class Sensor {                                   // 抽象接口: 只描述能力
public:
    virtual ~Sensor() = default;                 // ① 基类虚析构
    virtual void open() = 0;
    virtual void close() noexcept = 0;           // ② 释放不抛
    virtual std::string name() const = 0;
};

class LidarDriver final : public Sensor {
public:
    LidarDriver(std::string dev, int baud) : dev_(std::move(dev)), baud_(baud) {
        open();                                  // ③ 构造即获取
        std::printf("[open ] %s @ %d\n", dev_.c_str(), baud_);
    }
    ~LidarDriver() override { close(); }         // ④ 析构即释放
    LidarDriver(const LidarDriver&) = delete;             // 句柄独占
    LidarDriver& operator=(const LidarDriver&) = delete;
    LidarDriver(LidarDriver&& o) noexcept                 // 移动: 偷句柄并置空源
        : dev_(std::move(o.dev_)), baud_(o.baud_), open_(o.open_) { o.open_ = false; }

    void open() override { open_ = true; }
    void close() noexcept override {
        if (!open_) return;                      // ⑤ 幂等
        std::printf("[close] %s\n", dev_.c_str());
        open_ = false;
    }
    std::string name() const override { return "lidar:" + dev_; }
private:
    std::string dev_;
    int baud_;
    bool open_{false};
};

std::unique_ptr<Sensor> make_sensor(bool fail) {
    auto s = std::make_unique<LidarDriver>("/dev/ttyUSB0", 230400);
    if (fail) throw std::runtime_error("calibration failed");  // ⑥ s 在此被析构
    return s;                                                   // ⑦ 移动返回
}

int main() {
    try {
        auto a = make_sensor(false);
        auto b = make_sensor(true);              // 抛异常 → a 栈展开时析构
        std::printf("%s\n", b->name().c_str());
    } catch (const std::exception& e) {
        std::printf("[catch] %s\n", e.what());
    }
    std::printf("[main ] done\n");
    return 0;
}
```

关键语句：① 虚析构让 `delete Sensor*` 调到 `~LidarDriver`；② 析构隐式 `noexcept`，释放函数必须标 `noexcept`；③ 构造体内 `open()`，构造成功即可用；④ 正常退出与异常展开都会执行；⑤ 幂等避免 `double close` 误关复用的 fd；⑥ 栈展开自动清理，**无需在 catch 里手动 close**；⑦ 移动返回，C++17 还会 RVO。

```powershell
# Windows (MinGW-w64)
g++ -std=c++17 -Wall -Wextra -O2 driver_demo.cpp -o driver_demo.exe; .\driver_demo.exe
```

```bash
# Linux (Ubuntu 22.04)
g++ -std=c++17 -Wall -Wextra -O2 driver_demo.cpp -o driver_demo && ./driver_demo
```

预期输出（实测，两平台一致）：

```text
[open ] /dev/ttyUSB0 @ 230400
[open ] /dev/ttyUSB0 @ 230400
[close] /dev/ttyUSB0
[close] /dev/ttyUSB0
[catch] calibration failed
[main ] done
```

读法：两次 `open` 对应两个对象；**两行 `close` 分别来自 `make_sensor` 内被展开的 `s` 和 `try` 块里的 `a`**；之后才是 `catch`。只看到一行 `close` 说明有对象没析构（多半是拷贝或裸指针管理错误）。

落地：`ros2_control` 的 `SystemInterface` 就是这套模式——`on_init()` 校验参数、`on_activate()` 打开设备、`on_deactivate()` 关闭、析构兜底；上层 `controller_manager` 只持有接口指针，生命周期由框架而非回调顺序决定。

## 7. 实验（无硬件可复现）

**目标**：证明异常路径不泄漏；观察虚析构缺失的后果。**类型**：【仿真验证】+【理论推导】。

1. 保存 `driver_demo.cpp`，按上节命令编译运行。
2. 预期：2 次 `open`、2 次 `close`、`[main ] done`、退出码 0。
3. 成功判据：`open` 与 `close` 次数相等；`[catch]` 在第二行 `[close]` 之后；退出码 0。

**失败输出长什么样**：把 `Sensor` 的虚析构去掉（改成 `~Sensor() {}`），加 `-Wnon-virtual-dtor` 编译：

```bash
g++ -std=c++17 -Wall -Wextra -Wnon-virtual-dtor -O2 nonvirtual.cpp -o nonvirtual
```

实测输出（GCC 16.2，行号随文件而定）：

```text
nonvirtual.cpp:4:7: warning: 'class Sensor' has virtual functions and
accessible non-virtual destructor [-Wnon-virtual-dtor]
nonvirtual.cpp:10:7: warning: base class 'class Sensor' has accessible
non-virtual destructor [-Wnon-virtual-dtor]
```

运行后只看到基类那一次 `[close] base`，**派生类 `[close] lidar` 永远不打印**。判据：派生类输出缺失 + 编译器告警 = 虚析构缺失。

**用 ASan 抓内存错误（Linux）**：`g++ -std=c++17 -g -fsanitize=address,undefined -fno-omit-frame-pointer driver_demo.cpp -o driver_asan && ./driver_asan`。健康程序零输出；若二次访问已释放对象，会打印 `ERROR: AddressSanitizer: heap-use-after-free on address 0x...`，出现该行即失败。

## 8. 测试与故障排查

| 指标 | 测量方法 | 正常 | 异常 |
| --- | --- | --- | --- |
| fd 数量 | `ls /proc/<pid>/fd \| wc -l` | 启动后稳定 | 随重启/消息线性增长 |
| `open`/`close` 配对 | `strace -c -e openat,close` 或计数日志 | 相等 | 差值为泄漏数 |
| ASan | CI 跑 `-fsanitize=address` | 0 条 | 任一 `ERROR` 阻断合并 |

```text
现象: 运行数小时后打不开设备 / 内存上涨
├─ fd 泄漏: 异常路径漏 close → /proc/<pid>/fd 计数增长; 修法: RAII 包装
├─ 虚析构缺失: delete 基类指针 → 派生 close 日志从不出现; 修法: virtual ~Base
├─ 浅拷贝双释放: 两对象 delete 同一指针 → ASan double-free; 修法: 禁拷贝/深拷贝
└─ 锁未释放: 提前 return 绕过 unlock → 其他线程永久阻塞; 修法: lock_guard
```

**故障 1：标定失败后的 fd 泄漏**。现象：重试约 500 次后 `open: Too many open files`。证据：`lsof -p <pid> | wc -l` 远大于正常；`strace -f -e trace=openat,close` 显示 openat 多于 close。根因：构造里 `open()` 后 `throw`，对象是裸 `new` 且 catch 只 `return`。修法：fd 放进 RAII 成员，或构造失败时先 `close()` 再抛。

**故障 2：多态删除不触发派生析构**。现象：插件卸载后 `lsof /dev/ttyUSB0` 仍显示进程持有设备。证据：基类析构非虚，`-Wnon-virtual-dtor` 有告警；派生类析构日志从未出现。修法：接口基类一律 `virtual ~Base() = default;` 并把该警告加入 `-Werror`。

**故障 3：默认拷贝导致双重释放**。现象：把驱动对象按值传参，函数返回时崩溃，栈显示 `free(): double free detected`。证据：类内持有裸 `FILE*`，编译器生成的拷贝只复制指针。修法：`= delete` 拷贝，传递用 `unique_ptr` 或引用；确需拷贝则实现深拷贝。

## 9. 常见误区

1. **“析构里 close 一下就行”**：只要有一条路径（异常、提前 `return`）绕过手动 close 就泄漏；RAII 不是“多写一个析构”，而是不再依赖调用方记得。
2. **“拷贝构造 `= default` 最省事”**：持有裸指针/句柄时默认拷贝是浅拷贝，析构两次即 double free。要么禁用，要么用智能指针成员让默认版本正确。
3. **“virtual 只加在业务函数上”**：通过基类指针 `delete` 时非虚析构是 UB；今天全走 `unique_ptr<Derived>`，明天一个 `unique_ptr<Base>` 就踩雷。
4. **“析构里可以抛异常”**：析构默认 `noexcept`，抛则 `std::terminate`；释放失败应记日志并吞掉。

## 10. 自测与面试

**题 1（概念）** 什么是 RAII？相比 `finally` 释放有什么优势？

答：RAII 把资源获取放构造函数、释放放析构函数，使资源生命周期与作用域绑定。相比 `finally`：① C++ 没有 `finally`；② 对**每一条**提前返回与异常路径都生效，不必重复写清理；③ 可组合，成员析构由编译器级联；④ 能表达所有权（`unique_ptr` 独占、`shared_ptr` 共享），而 `finally` 只是控制流。

**题 2（原理）** 为什么多态基类析构必须虚？非虚会怎样？

答：`delete p`（`p` 为 `Base*`）按静态类型只调 `Base::~Base()`，再按 `Base` 大小释放内存。派生成员不析构：`string`/`vector` 的堆缓冲泄漏、fd 不关闭；若对象实际更大还可能堆损坏。标准规定这是 UB。修法：`virtual ~Base() = default;`。

**题 3（工程）** 设计相机驱动接口：支持 USB/GigE、上层不关心型号、禁止拷贝、异常安全。

答：

```cpp
class Camera {
public:
    virtual ~Camera() = default;
    virtual void start() = 0;                       // 失败抛异常
    virtual void stop() noexcept = 0;               // 供析构调用
    virtual bool grab(Image& out) = 0;              // false = 超时
};
std::unique_ptr<Camera> make_camera(const Config&); // 工厂
```

纯虚接口 + 虚析构支持多态；工厂返回 `unique_ptr` 表达独占并禁止拷贝；`start()` 失败抛异常（配置/设备错误），`grab()` 用返回值表达可恢复超时（异常不适合高频路径）；`stop()` 标 `noexcept` 供析构调用；实现类内用 RAII 成员实现零法则。新增 GigE 只需实现接口，上层零改动。

**题 4（排障）** 现场反馈：节点每重启一次，`/dev/ttyUSB0` 更难打开，最终要重启系统。排查步骤？

答：① `lsof /dev/ttyUSB0`、`ls /proc/$(pgrep -f node)/fd | wc -l` 看残留；② `strace -f -e trace=openat,close` 统计是否配对；③ 查所有 `open`/`new` 是否有 RAII 包装，重点看构造失败、catch、提前 return；④ 查是否 `delete Base*` 而析构非虚；⑤ 修复为 `FileHandle` 成员（构造 open、析构 close、禁拷贝、`noexcept` 移动）并删掉手写 close；⑥ 回归：连续 1000 次“启动-异常-退出”，fd 计数回到基线。

## 11. 关联

- 前置：[[03-编程与开发基础/03-C++/C++内存模型与指针]]（生命周期、悬垂与泄漏的底层原因）
- 前置：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（fd 上限、栈展开与线程栈）
- 对照：[[03-编程与开发基础/02-Python/Python面向对象与工程结构]]（`with` 与 RAII 的异同）
- 下游：[[03-编程与开发基础/03-C++/C++多线程与并发]]（`lock_guard` 是 RAII 在同步上的应用）
- 协作：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（把 `-Wall -Werror` 与 sanitizer 写进构建）
- 测试：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（用假设备测构造失败与析构路径）
- 排障：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（`terminate`/`double free` 的栈回溯）
- 跨模块：[[07-ROS与机器人仿真/01-ROS2基础/节点生命周期与执行器]]（生命周期节点与 RAII 同构）

## 12. 参考资料

- cppreference: "RAII"、"Destructors"，<https://en.cppreference.com/w/cpp/language/raii>，访问日期 2026-12-03。
- C++ Core Guidelines: "R. Resource management"、"C. Classes and class hierarchies"，<https://isocpp.github.io/CppCoreGuidelines/>，访问日期 2026-12-03。
- ISO/IEC 14882:2017 [expr.delete]、[class.dtor]（段落号以所购版本为准）。
- 实测输出基于 GCC 16.2.0（MinGW-w64, x86-64）；不同版本告警措辞可能不同。
