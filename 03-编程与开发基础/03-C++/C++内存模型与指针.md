---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# C++ 内存模型与指针（Memory Model & Pointers）

> 解释“为什么这个指针指向的对象已经没了”“为什么 free 之后程序没崩反而更危险”，以及如何用工具在 1 分钟内抓到这类 bug。

## 1. 为什么需要它

C++ 是机器人实时节点的主力语言：`ros2_control` 的硬件接口、`rclcpp` 的回调、点云库 PCL 的底层、驱动 SDK 都是 C++。它给的自由也带来最多的崩溃：

- 节点跑 3 分钟后 `Segmentation fault (core dumped)`，日志停在“开始处理第 1000 帧”。
- 回调里把局部变量的地址存进队列，异步线程读到已释放的栈内存，数据是随机的乱码。
- `new` 出来的对象在异常路径上没 `delete`，长时间运行 RSS 缓慢上涨。
- 只在 `-O2` 下才出错，`-O0` 一切正常——典型的未定义行为（UB）。
- 用 `std::vector` 存指针，`push_back` 触发扩容后旧指针全部失效，程序随机崩。

这些问题的根源都在**对象的生命周期与存储位置**。理解栈/堆/静态区的差异、指针与所有权的语义、以及“悬垂”与“泄漏”的成因，才能写出可长期运行的代码。**C++ 的 bug 不是“偶尔出错”，而是未定义行为在不同编译器/优化级别下的不同表现**。

与 Python 对比：Python 有引用计数与 GC，对象活到没人引用为止；C++ 的对象在作用域结束（栈）或显式释放（堆）时立刻销毁，之后任何访问都是 UB，不报错、不保证崩溃。

## 2. 前置知识与边界

- 进程地址空间、栈帧、函数调用约定。见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 编译与链接的基本流程（源文件 → 目标文件 → 可执行文件），详见 [[03-编程与开发基础/04-软件开发工具/CMake构建系统]]。
- 能读写简单 C++：`#include`、`class`、`main`。

对照阅读 [[03-编程与开发基础/02-Python/Python数据类型与内存模型]] 会更快建立“值/引用”的差别。

**不覆盖**：C++20 的 concepts/ranges 细节、`std::pmr` 内存资源、自定义分配器、无锁编程的内存序（放在 [[03-编程与开发基础/03-C++/C++多线程与并发]]）、编译器的具体 ABI。文中以 **C++17**、GCC 11+ 为准。

## 3. 直观理解

### 3.1 四个存储区

| 区域 | 谁分配 | 生命周期 | 典型内容 |
| --- | --- | --- | --- |
| 栈 stack | 编译器自动 | 作用域结束即销毁 | 局部变量、参数、返回地址 |
| 堆 heap | `new`/`malloc` | 手动或智能指针管理 | 大对象、运行时才知道大小的数组 |
| 静态区 data/bss | 加载器 | 整个进程 | 全局变量、`static` 成员 |
| 常量区 rodata | 加载器 | 整个进程，只读 | 字符串字面量、`const` 全局 |

栈像一摞盘子：函数进入时压入一帧，返回时整帧弹出；弹出后那块地址还在，但内容随时会被下一个函数覆盖。**返回局部变量的地址**就是把盘子端走后还指着那个位置。

### 3.2 指针是门牌号，引用是别名

```cpp
int a = 42;
int* p = &a;       // p 存的是 a 的地址
int& r = a;        // r 是 a 的另一个名字, 不占独立存储(语义上)
*p = 7;            // a 变成 7
r = 9;             // a 变成 9
```

区别：指针可以为 `nullptr`、可以重新指向、可以做算术；引用必须初始化、不能改绑、不能为空（合法代码中）。**函数参数用 `const T&` 表示“只读且不拷贝”，用 `T*` 表示“可为空/需要改指向”，用 `T&` 表示“必须存在且要修改”**。

### 3.3 手算一次悬垂

```cpp
int* make() { int x = 5; return &x; }   // 返回栈地址, UB
```

函数返回后栈帧弹出，`x` 的地址可能立刻被 `printf` 的内部调用覆盖。读到的值可能是 5、可能是 0、可能是任意数——**“有时候能跑”正是 UB 最危险的地方**。

## 4. 原理与数学

### 4.1 地址、对齐与填充

每个类型有对齐要求（`alignof(T)`），通常是其大小的整数倍（`int` 4、`double` 8）。结构体成员按声明顺序排列，编译器插入填充字节使每个成员满足对齐：

```cpp
struct A { char c; int i; };      // sizeof = 8 (1 + 3 填充 + 4)
struct B { int i; char c; };      // sizeof = 8
struct C { char c; double d; int i; };  // sizeof = 24
```

`offsetof(A, i) == 4`。这解释了“为什么调整成员顺序能省内存”“为什么把结构体 `reinterpret_cast` 成字节数组再按偏移解析会错位”。**跨进程/跨语言传结构体时，必须按字节协议序列化，不能直接 `memcpy` 结构体**。

### 4.2 缓存友好性

CPU 从内存读数据按缓存行（cache line，通常 64 字节）为单位。连续访问相邻元素能命中同一缓存行；随机跳转则每次都可能 miss。设缓存命中耗时 1 ns、内存访问 100 ns：

- 顺序遍历 `std::vector<int>`：约 1–2 ns/元素；
- 遍历 `std::list<int>` 或指针数组：约 50–100 ns/元素。

差 50 倍，与算法复杂度无关，纯内存布局。机器人里点云用 `struct {float x,y,z;}` 的连续数组（AoS）还是三个独立数组（SoA），会直接影响滤波与最近邻的速度。

### 4.3 缓存行与伪共享

多线程写同一缓存行里的不同变量，会互相使对方缓存失效（伪共享，false sharing）。缓解办法是把热点变量按 64 字节对齐隔离（`alignas(64)`）。这是“为什么 4 个线程加 4 个独立计数器反而更慢”的原因。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A["new T(...)"] --> B["operator new 分配内存"]
    B --> C["构造函数初始化对象"]
    C --> D["返回 T* 指针"]
    D --> E["使用对象"]
    E --> F["delete p"]
    F --> G["析构函数"]
    G --> H["operator delete 归还内存"]
    E --> I["异常/提前 return 未 delete"]
    I --> J["内存泄漏"]
    E --> K["delete 后继续用 p"]
    K --> L["悬垂指针: UB"]
```

### 所有权模型

| 表达 | 含义 | 谁负责释放 |
| --- | --- | --- |
| `T*` 裸指针 | 观察者（通常） | 不负责，除非文档明确 |
| `T&` | 必然存在的引用 | 不负责 |
| `std::unique_ptr<T>` | 独占所有权 | 析构时自动 `delete` |
| `std::shared_ptr<T>` | 共享所有权 | 最后一个引用消失时 |
| `std::weak_ptr<T>` | 观察 shared 对象 | 不负责，用前 `lock()` |

工程铁律：**函数参数用裸指针/引用表示“不持有”，返回值或成员用智能指针表示“持有”**。裸指针 `new` 出来的对象只有一种情况可以接受：立刻交给智能指针接管。

## 6. 工程实现

### 6.1 一个最小可复现的悬垂与泄漏

```cpp
// demo.cpp
#include <cstdio>
#include <cstring>

int* dangling() {
    int x = 42;
    return &x;              // 返回栈地址
}

int main() {
    int* p = dangling();
    std::printf("dangling value = %d\n", *p);   // UB, 可能打印任意值

    char* buf = new char[64];
    std::strcpy(buf, "leak");                    // 没有 delete[]
    std::printf("buf = %s\n", buf);
    return 0;
}
```

编译与运行：

```bash
g++ -std=c++17 -g -O0 -fsanitize=address demo.cpp -o demo && ./demo
```

`-g` 保留调试信息、`-O0` 关闭优化便于定位、`-fsanitize=address` 启用 AddressSanitizer（ASan）。预期输出会直接报错并退出：

```text
==ERROR: AddressSanitizer: stack-use-after-return on address ...
SUMMARY: AddressSanitizer: stack-use-after-return demo.cpp:6 in dangling()
```

ASan 把“静默的 UB”变成“精确到行的报错”，这是 C++ 开发最值得养成的习惯：**本地测试一律开 ASan**。

### 6.2 智能指针的正确用法

```cpp
#include <memory>
#include <vector>

struct Frame { std::vector<float> data; };

void consume(const Frame& f);            // 只读, 引用

std::unique_ptr<Frame> make_frame() {
    auto f = std::make_unique<Frame>();
    f->data.resize(1024);
    return f;                            // 移动语义, 无拷贝
}

int main() {
    auto owner = make_frame();           // 独占
    consume(*owner);                     // 传引用, 不转移所有权
    std::shared_ptr<Frame> shared = std::move(owner);  // 转共享
    std::weak_ptr<Frame> weak = shared;  // 观察
    if (auto locked = weak.lock()) {     // 用前检查对象是否还在
        consume(*locked);
    }
}
```

要点：`make_unique`/`make_shared` 避免手写 `new`；`unique_ptr` 只能移动不能拷贝；`weak_ptr` 打破循环引用（`shared_ptr` 互指会导致永不释放）。

### 6.3 机器人中的落地

- **消息回调**：ROS2 的 `std::shared_ptr<const Msg>` 是零拷贝发布的基础，回调里不要 `delete` 或长期持有裸指针。
- **驱动对象**：`std::unique_ptr<Driver>` 作为节点成员，析构时自动关设备（RAII，见 [[03-编程与开发基础/03-C++/C++面向对象与RAII]]）。
- **点云缓冲**：预分配 `std::vector<Point>` 并 `reserve`，避免每帧扩容；跨线程传递用 `std::shared_ptr<const Cloud>` 而不是裸指针。

## 7. 实验（无硬件可复现）

【仿真验证】只需 g++ 与 Linux（WSL2 亦可）。

### 实验 A：ASan 抓悬垂访问

```bash
cat > dang.cpp <<'EOF'
#include <cstdio>
int* bad() { int x = 7; return &x; }
int main() { int* p = bad(); std::printf("%d\n", *p); return 0; }
EOF
g++ -std=c++17 -g -O0 -fsanitize=address dang.cpp -o dang
./dang; echo "exit=$?"
```

预期：打印 `stack-use-after-return` 报告，`exit=1`。判据：能指出报告中 `READ of size 4` 的地址对应哪一行、哪个函数。

### 实验 B：泄漏检测

```bash
cat > leak.cpp <<'EOF'
#include <cstdio>
int main() {
    for (int i = 0; i < 100; ++i) { int* p = new int[16]; p[0] = i; }
    std::puts("done");
    return 0;
}
EOF
g++ -std=c++17 -g -O0 -fsanitize=address leak.cpp -o leak
ASAN_OPTIONS=detect_leaks=1 ./leak; echo "exit=$?"
```

预期：先打印 `done`，退出时输出 `LeakSanitizer: detected memory leaks` 与 100 次分配的直接堆栈，`exit=1`。判据：能读出“分配发生在 `main` 的 `new int[16]`”，并知道修复方式是 `delete[]` 或 `std::vector<int>`。

### 实验 C：对齐与结构体大小

```bash
cat > align.cpp <<'EOF'
#include <cstdio>
#include <cstddef>
struct A { char c; int i; };
struct B { int i; char c; };
struct C { char c; double d; int i; };
int main() {
    std::printf("A=%zu off(i)=%zu\n", sizeof(A), offsetof(A, i));
    std::printf("B=%zu C=%zu\n", sizeof(B), sizeof(C));
    return 0;
}
EOF
g++ -std=c++17 align.cpp -o align && ./align
```

预期（x86-64）：`A=8 off(i)=4`、`B=8 C=24`。判据：能解释填充字节的来源，并说明为什么把 `double` 放前面能减小结构体。

## 8. 测试与故障排查

### 8.1 指标与判据

| 指标 | 方法 | 正常 | 异常 |
| --- | --- | --- | --- |
| 内存错误 | ASan 运行全套测试 | 0 报告 | 任一报告即阻断合并 |
| 泄漏 | `detect_leaks=1` | 0 字节 | 增长需定位 |
| 未初始化读 | MSan/Valgrind | 0 | 偶发乱值 |
| RSS 增长 | `ps -o rss=` 长跑 | 稳定 | 线性增长 |
| 对象数 | 自定义计数器/`shared_ptr::use_count` | 符合预期 | 单调递增=循环引用 |

### 8.2 故障树

```text
现象: 段错误 / 随机数据 / 只在 -O2 崩
├─ 悬垂指针: 访问已释放的栈或堆 -> ASan 复现, 查生命周期
├─ 越界写: 数组下标超限毁坏相邻对象 -> ASan 报 heap-buffer-overflow
├─ 未初始化: 读到随机值 -> Valgrind/MSan, 或初始化所有成员
├─ double free / 重复释放 -> ASan 报 attempting double-free
└─ 迭代器/指针失效: vector 扩容后旧指针悬空 -> 用索引或先 reserve
```

### 8.3 三个真实故障模式

**故障 1：vector 扩容导致指针失效**。现象：把 `&vec[i]` 存进回调，之后 `push_back` 触发扩容，回调里读到垃圾。证据：ASan 报 `heap-use-after-free`，地址正是旧缓冲区。修法：改用 `std::deque`/`std::list`（不保证连续）或用索引 + 每次重新取地址；或提前 `reserve` 到最大容量。

**故障 2：跨线程传递栈对象地址**。现象：高频回调偶发读到错乱数据。证据：回调把 `&local` 塞进队列，工作线程稍后读取。修法：按值传 `std::shared_ptr<const T>`，或用 `std::move` 转移所有权；接口签名的所有权语义必须写清。

**故障 3：`new[]` 配 `delete`（不配对）**。现象：ASan 报 `alloc-dealloc-mismatch` 或运行时堆损坏。证据：`new int[16]` 配 `delete p`。修法：`new[]` 必须 `delete[]`；更好的做法是根本不写裸 `new`，用 `std::vector`/`std::make_unique<T[]>`。

## 9. 常见误区

1. **“程序没崩就是没 bug”**：UB 的表现依赖编译器、优化级别、内存布局。没崩只是“这次恰好”，明天换台机器就崩。
2. **“`delete` 之后指针自动变空”**：不会。`delete p` 只释放对象，`p` 仍是原地址（悬垂）。释放后立刻 `p = nullptr` 是自保习惯。
3. **“智能指针就没有内存问题”**：`shared_ptr` 互指会形成循环引用永不释放；`unique_ptr` 误用 `.release()` 会泄漏；`shared_ptr` 的引用计数操作有原子开销，热路径滥用会变慢。
4. **“栈比堆快，所以都放栈上”**：栈空间有限（默认几 MB），大数组会栈溢出；且栈对象生命周期受作用域限制，跨作用域传递会悬垂。大小与生命周期决定放哪。
5. **“`-O2` 出问题就退回 `-O0`”**：这是掩盖 UB 而不是修复。正确做法是开 ASan/UBSan 在 `-O1`/`-O2` 下复现并修根因。

## 10. 自测与面试

**题 1（概念）** 栈、堆、静态区的区别？返回局部变量的地址为什么错？

答：栈由编译器自动分配释放，随作用域进出；堆由 `new/malloc` 手动管理；静态区在进程整个生命周期存在。局部变量在栈上，函数返回时栈帧弹出、对象销毁，返回其地址得到悬垂指针，后续访问是 UB（可能读到被覆盖的值，也可能崩溃）。

**题 2（原理）** `sizeof(struct {char c; int i;})` 为什么是 8 而不是 5？

答：`int` 要求 4 字节对齐，编译器在 `c` 后插入 3 字节填充，使 `i` 的偏移为 4；结构体自身对齐取成员最大对齐（4），总大小向上取整到 4 的倍数即 8。成员顺序影响填充量，调整顺序可减小体积。

**题 3（工程）** 设计一个“回调注册”接口，要求调用方不负责释放、被调方可能销毁。给出签名并说明理由。

答：用 `std::weak_ptr<Callback>` 或裸指针 + 明确的注销契约：

```cpp
class Registry {
public:
    void add(std::weak_ptr<Callback> cb);   // 不延长生命周期
    void notify();
private:
    std::vector<std::weak_ptr<Callback>> cbs_;
};
```

`notify` 里 `if (auto sp = w.lock()) sp->on_event();`，对象销毁后自动失效，不会调用已释放对象。若用 `shared_ptr` 存储，注册方退出后回调对象仍活着，可能访问已销毁的资源。

**题 4（排障）** 节点每小时崩一次，`dmesg` 有 `segfault at ... ip ...`，但本地跑 10 分钟不复现。给出你的排查步骤。

答：① 用 `gdb` 打开 core（`ulimit -c unlimited`，`coredumpctl` 或 `gdb ./node core`）看崩溃线程与栈；② 本地用 ASan + 相同负载（`ros2 bag play` 循环）复现；③ 检查三类高频原因：跨线程传递栈地址、容器扩容导致指针/迭代器失效、消息生命周期（`shared_ptr` 未持有就异步使用）；④ 若是偶发且与时间相关，查定时器回调与对象销毁的竞态；⑤ 修复后加 ASan 回归到 CI。

## 11. 关联

- 前置：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（进程地址空间、线程栈大小）
- 前置：[[03-编程与开发基础/02-Python/Python数据类型与内存模型]]（引用语义对照）
- 下游：[[03-编程与开发基础/03-C++/C++面向对象与RAII]]（构造/析构与所有权）
- 下游：[[03-编程与开发基础/03-C++/C++多线程与并发]]（共享内存、原子与内存序）
- 下游：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（core dump 与 ASan 之外的手段）
- 协作：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（编译选项与 sanitizer 开关）
- 测试：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（把 ASan 纳入测试流水线）
- 跨模块：[[07-ROS与机器人仿真/03-ROS2开发/rclcpp节点开发实践]]（`shared_ptr` 消息与回调生命周期）
- 跨模块：[[05-嵌入式开发/01-嵌入式基础/MCU体系结构与存储器映射]]（嵌入式侧的静态分配与栈限制）

## 12. 参考资料

- cppreference: "Storage duration"、"Pointer"、"Alignment"，<https://en.cppreference.com/w/cpp/language/storage_duration>，访问日期 2026-12-03。
- AddressSanitizer 官方文档（含 LeakSanitizer），<https://clang.llvm.org/docs/AddressSanitizer.html>，访问日期 2026-12-03。
- Valgrind 手册，<https://valgrind.org/docs/manual/manual.html>，访问日期 2026-12-03。
- C++ Core Guidelines: "R. Resource management"、"F. Functions"，<https://isocpp.github.io/CppCoreGuidelines/>，访问日期 2026-12-03。
- 具体结构体布局与 ABI 以目标平台 ABI 文档为准（x86-64 SysV / ARM64），待核实跨平台差异。
