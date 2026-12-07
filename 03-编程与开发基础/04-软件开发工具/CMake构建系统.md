---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# CMake 构建系统（CMake Build System）

> 把“几十个源文件、若干库、一堆编译选项”写成一份可复现的 `CMakeLists.txt`，让本机、CI、交叉编译产出一致的结果。

## 1. 为什么需要它

机器人 C++ 项目的真实规模：一个驱动包 5 个源文件、一个算法包 20 个、依赖 PCL/Eigen/OpenCV/rclcpp，还要区分 Debug/Release、本机/ARM 交叉编译。如果靠手写命令：

`g++ -std=c++17 -O2 -I/usr/include/eigen3 -I/opt/ros/humble/include -L/opt/ros/humble/lib -lrclcpp src/a.cpp src/b.cpp src/c.cpp -o node`

会立刻遇到四个问题：**命令越写越长且不可读**；**依赖的 include/lib 路径靠人记**；**换台机器路径全变**；**改一个文件要重编全部**。CMake 解决的就是“用声明式描述目标（target）及其依赖，由工具生成正确的编译命令”。

与 Makefile 对比：Makefile 直接描述“文件 → 命令”的规则，跨平台要写两套；CMake 描述“库/可执行文件 + 依赖 + 属性”，再生成 Makefile 或 Ninja 文件，跨平台与依赖传递由工具处理。ROS 2 的 `ament_cmake` 就是 CMake 的一层封装，`colcon build` 最终调用的仍是 CMake。

## 2. 前置知识与边界

- 编译/链接的基本概念（源文件 → 目标文件 → 可执行文件）：见 [[03-编程与开发基础/03-C++/C++内存模型与指针]]。
- 头文件、类与 RAII、库接口设计：见 [[03-编程与开发基础/03-C++/C++面向对象与RAII]]。
- 命令行与目录操作：见 [[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]。

**覆盖**：编译链接流程、`CMakeLists.txt` 结构、target 与依赖传递、`find_package`、静态/动态库、`install`、交叉编译、与 colcon/ament 的关系、构建故障排查。
**不覆盖**：CMake 语言编程细节（函数/宏/生成器表达式大全）、Bazel/Meson 对比、包管理器（vcpkg/conan）。以 **CMake 3.22+**、Ubuntu 22.04、GCC 11 为准。

## 3. 直观理解

| 概念 | 类比 | 说明 |
| --- | --- | --- |
| `CMakeLists.txt` | 菜谱 | 声明要做什么菜（target）、需要什么原料（依赖） |
| `cmake` 配置阶段 | 采购+排工序 | 检查原料是否存在（`find_package`），生成具体工序单 |
| 构建目录 `build/` | 厨房 | 所有中间产物与成品，不污染源码 |
| 生成器 `Ninja`/`Unix Makefiles` | 厨具 | 同一份工序单可用不同工具执行 |

**源码目录（source）与构建目录（build）必须分开**。在源码目录里直接 `cmake .` 会生成一堆 `CMakeCache.txt`、`CMakeFiles/`，很快把仓库搞脏，且无法同时保留 Debug 与 Release 两套配置。

## 4. 原理与数学

### 4.1 从源码到可执行文件的四步

| 阶段 | 输入 → 输出 | 工具 | 常见错误 |
| --- | --- | --- | --- |
| 预处理 | `.cpp` + 头文件 → `.ii` | `g++ -E` | `fatal error: xxx.h: No such file` |
| 编译 | `.ii` → `.o`（汇编） | `g++ -c` | 语法错误、模板实例化失败 |
| 汇编 | 汇编 → `.o`（机器码） | `as` | 极少 |
| 链接 | 多个 `.o` + 库 → 可执行 | `ld` | `undefined reference to ...` |

关键区别：**编译错误**是“这个文件本身不合法”；**链接错误**是“符号找不到或重复”。前者查头文件与语法，后者查库是否链接、函数是否定义、`extern "C"` 是否缺失。

### 4.2 target 与依赖传递

CMake 的核心抽象是 target（可执行文件或库），每个 target 有三类属性：

| 属性 | 作用 | 例子 |
| --- | --- | --- |
| `PRIVATE` | 只自己用，不传给依赖方 | 内部实现用的头文件目录 |
| `PUBLIC` | 自己用，也传给依赖方 | 库的公开头文件目录 |
| `INTERFACE` | 自己不用，只传给依赖方 | 纯头文件库（header-only） |

若 `robot_core` 用 `PUBLIC` 暴露 `include/`，则链接它的 `robot_app` 自动获得该 include 路径——**这就是“依赖传递”**，也是 CMake 比手写 `-I` 强大的地方。设依赖图为 $G=(V,E)$，target 的最终编译参数是沿 $E$ 传递闭包上的 `PUBLIC`/`INTERFACE` 属性并集；`PRIVATE` 不参与传递。

### 4.3 静态库与动态库

| 类型 | 产物 | 链接时机 | 优点 | 缺点 |
| --- | --- | --- | --- | --- |
| 静态库 `STATIC` | `.a` | 编译期复制进可执行文件 | 部署简单、无运行时依赖 | 体积大、更新需重编 |
| 动态库 `SHARED` | `.so` | 运行时加载 | 多进程共享、可单独升级 | 需管理 `RPATH`/`LD_LIBRARY_PATH`、ABI 兼容 |

机器人部署常见做法：算法库用 `SHARED` 方便热更新，驱动与工具链用 `STATIC` 减少现场依赖；交叉编译到 ARM 时尤其要注意目标板上的 `.so` 版本必须与编译时一致（glibc/ABI 不匹配会在运行时 `symbol not found`）。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A["CMakeLists.txt"] --> B["cmake 配置: 检查编译器/依赖"]
    B --> C["生成 build/CMakeCache.txt 与构建文件"]
    D --> E["链接: 可执行 / 静态库 / 动态库"]
    E --> F["install: 安装到 prefix"]
    E --> G["cmake --install: 安装到 prefix"]
    B --> H["缺依赖: CMake Error, 停止"]
    D --> I["编译错误: 定位到源文件行"]
    E --> J["链接错误: undefined reference"]
```

| 参数 | 作用 | 典型值 | 调大/调小的影响 |
| --- | --- | --- | --- |
| `CMAKE_BUILD_TYPE` | 优化与调试信息 | `Release`/`Debug`/`RelWithDebInfo` | Debug 便于调试但慢 2–5 倍 |
| `CMAKE_CXX_STANDARD` | 语言标准 | `17` | 低于依赖要求会编译失败 |
| `-j N` | 并行编译任务数 | 物理核数 | 过大内存不足会 OOM |
| `CMAKE_INSTALL_PREFIX` | 安装根目录 | `/usr/local`、`/opt/robot` | 影响运行时查找路径 |

## 6. 工程实现

最小但完整的工程：一个库 `robot_core` + 一个可执行 `robot_app` + 一个测试。

```text
robot_ws/
├── CMakeLists.txt
├── include/robot/driver.hpp
├── src/driver.cpp
└── app/main.cpp
```

`include/robot/driver.hpp`：

```cpp
#pragma once
#include <string>

class LidarDriver {
public:
    explicit LidarDriver(std::string dev);
    std::string name() const;
private:
    std::string dev_;
};
```

`src/driver.cpp`：

```cpp
#include "robot/driver.hpp"
#include <utility>

LidarDriver::LidarDriver(std::string dev) : dev_(std::move(dev)) {}
std::string LidarDriver::name() const { return "lidar:" + dev_; }
```

`app/main.cpp`：

```cpp
#include "robot/driver.hpp"
#include <cstdio>

int main() {
    LidarDriver d("/dev/ttyUSB0");
    std::printf("%s\n", d.name().c_str());
    return 0;
}
```

`CMakeLists.txt`：

```cmake
cmake_minimum_required(VERSION 3.16)
project(robot_ws LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)              # ① 统一语言标准
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)           # 只用标准 C++, 不用 GNU 扩展

add_library(robot_core STATIC src/driver.cpp)          # ② 库 target
target_include_directories(robot_core PUBLIC include)  # ③ PUBLIC: 依赖方自动获得
target_compile_options(robot_core PRIVATE -Wall -Wextra)

add_executable(robot_app app/main.cpp)                 # ④ 可执行 target
target_link_libraries(robot_app PRIVATE robot_core)    # ⑤ 链接库, 自动继承 include

install(TARGETS robot_app robot_core                  # ⑥ 安装规则
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)       # ⑦ 安装公开头文件
```

配置与构建：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/robot_app
```

典型配置输出（CMake 3.22，Ubuntu 22.04）：

```text
-- The CXX compiler identification is GNU 11.4.0
-- Check for working CXX compiler: /usr/bin/c++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
-- Configuring done
-- Generating done
-- Build files have been written to: /home/dev/robot_ws/build
```

构建输出（增量编译只编改动的文件）：

```text
[ 25%] Building CXX object CMakeFiles/robot_core.dir/src/driver.cpp.o
[ 50%] Linking CXX static library librobot_core.a
[ 75%] Building CXX object CMakeFiles/robot_app.dir/app/main.cpp.o
[100%] Linking CXX executable robot_app
```

运行 `./build/robot_app` 输出 `lidar:/dev/ttyUSB0`。测试 target 的写法与可执行文件相同（`add_executable` + `target_link_libraries` + `add_test`），详见 [[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]。

关键语句：① 标准设在顶层，所有 target 继承；② `add_library` 生成 `librobot_core.a`；③ `PUBLIC` 让 `robot_app` 无需再写 `target_include_directories`；④ 每个 target 独立编译，互不污染；⑤ `PRIVATE` 表示“我需要它，但不把它暴露给链接我的人”；⑥ `install` 是打包/部署的唯一正确出口，不要用 `cp` 手工拷贝产物；⑦ 头文件用 `install(DIRECTORY ...)` 安装，因 target 未声明 `PUBLIC_HEADER`。

### 依赖外部包

```cmake
find_package(Eigen3 3.3 REQUIRED NO_MODULE)      # header-only, 提供 Eigen3::Eigen
find_package(OpenCV REQUIRED)                     # 提供 opencv_core 等
target_link_libraries(robot_core PUBLIC Eigen3::Eigen PRIVATE ${OpenCV_LIBS})
```

`find_package` 有两种模式：**Config 模式**读 `<Pkg>Config.cmake`（现代库都提供，如 `Eigen3::Eigen`）；**Module 模式**读 CMake 自带的 `Find<Pkg>.cmake`。优先用带命名空间的 imported target（`Eigen3::Eigen`），它自带 include 路径与编译选项，比手工用 `${OpenCV_INCLUDE_DIRS}` 可靠。

### 与 colcon / ament 的关系

ROS 2 的 `colcon build` 会遍历工作空间里每个包的 `package.xml` 与 `CMakeLists.txt`，对每个包执行“配置 → 构建 → 安装”，底层就是 CMake。`ament_cmake` 在标准 CMake 之上加了：包依赖声明（`package.xml`）、`ament_target_dependencies`、环境脚本生成（`setup.bash`）。所以排障时先分清层次：**是 CMake 配置失败，还是 colcon 找不到包**。

## 7. 实验（无硬件可复现）

**类型**：【仿真验证】，只需 GCC 与 CMake。

1. 按上述目录建工程（5 个文件），执行配置与构建命令。
2. 预期：配置输出 `Configuring done` / `Generating done`；构建生成 `librobot_core.a` 与 `robot_app`；运行输出 `lidar:/dev/ttyUSB0`。
3. 成功判据：`./build/robot_app` 输出正确；重复执行 `cmake --build build` 显示 `ninja: no work to do`（或 make 无动作）。
4. **失败输出 A（缺 include）**：删掉 `target_include_directories` 后构建：

```text
app/main.cpp:1:10: fatal error: robot/driver.hpp: No such file or directory
    1 | #include "robot/driver.hpp"
      |          ^~~~~~~~~~~~~~~~~~
compilation terminated.
```

另一种失败是删掉 `target_link_libraries` 后的链接错误：`undefined reference to 'LidarDriver::LidarDriver(std::string)'`。判据：`fatal error` 在编译阶段（查 include），`undefined reference` 在链接阶段（查库与定义）。停止方式：命令自行结束。

## 8. 测试与故障排查

| 指标 | 定义 | 正常 | 异常 |
| --- | --- | --- | --- |
| 全量构建时间 | 清理后 `time cmake --build build -j` | 与代码量线性 | 突然翻倍 = 头文件依赖爆炸 |
| 增量构建时间 | 改一个 `.cpp` 后重建 | < 5 s | 改一行编全仓 = 头文件被到处 include |
| 警告数 | `-Wall -Wextra` 输出条数 | 0 | > 0 应修或 `-Werror` 阻断 |

```text
现象: 配置失败 / 编译失败 / 链接失败 / 运行找不到库
├─ find_package 找不到: 未安装或 CMAKE_PREFIX_PATH 未设置 → 看 CMakeError.log
├─ 头文件找不到: target_include_directories 缺失或 PRIVATE/PUBLIC 用错
├─ undefined reference: 没链接库 / 库顺序错 / C++ 调 C 缺 extern "C"
├─ 重复定义: 头文件里定义了非 inline 函数/全局变量 → 改 inline 或放 .cpp
└─ 运行时报 cannot open shared object: RPATH/LD_LIBRARY_PATH 未包含库目录
```

**故障 1：`find_package(OpenCV)` 失败**。现象：`CMake Error at CMakeLists.txt:5 (find_package): By not providing "FindOpenCV.cmake" ...`。证据：`dpkg -l | grep opencv` 显示未安装，或装在 `/opt` 下未进 `CMAKE_PREFIX_PATH`。修法：安装 `libopencv-dev`，或 `cmake -S . -B build -DOpenCV_DIR=/opt/opencv/lib/cmake/opencv4`；用 `cmake --debug-find` 看搜索路径。

**故障 2：改了 `CMakeLists.txt` 但行为没变**。现象：新增源文件后构建仍不编译它。证据：`build/CMakeCache.txt` 是旧的，`cmake --build` 只做增量。修法：`rm -rf build && cmake -S . -B build`；CMake 会自动重配，但缓存变量（如 `CMAKE_BUILD_TYPE`）不会因文件修改而重置。

**故障 3：运行时 `error while loading shared libraries: librobot_core.so`**。现象：可执行文件在本机 build 目录能跑，`make install` 到 `/opt/robot` 后跑不起来。证据：`ldd ./robot_app | grep "not found"`。根因：动态库不在默认搜索路径。修法：设置 `CMAKE_INSTALL_RPATH`（如 `$ORIGIN/../lib`），或在 `/etc/ld.so.conf.d/` 注册路径后 `ldconfig`；不要把 `LD_LIBRARY_PATH` 当长期方案。

## 9. 常见误区

1. **“在源码目录 `cmake .` 更方便”**：会污染源码树、无法并行保存多套配置、`.gitignore` 难写。始终 `-S . -B build`（源与构建分离）。
2. **“`include_directories` 全局加路径就行”**：全局命令影响所有 target，导致隐性依赖与编译变慢。用 `target_include_directories` 精确到 target，并用 `PUBLIC/PRIVATE` 表达传递性。
3. **“库链接顺序无所谓”**：GNU ld 从左到右解析，被依赖的库要放在依赖它的目标**之后**；`target_link_libraries` 已按依赖图排序，手写 `g++` 时才会踩坑。
4. **“Debug 版直接发给现场”**：`-O0 -g` 体积大、速度慢 2–5 倍，还可能暴露源码路径。发布用 `Release` 或 `RelWithDebInfo`（带符号但优化）。

## 10. 自测与面试

**题 1（概念）** CMake 的配置阶段和构建阶段分别做什么？为什么必须分离源码目录与构建目录？

答：配置阶段读取 `CMakeLists.txt`，检测编译器与依赖、求值变量与生成器表达式，把结果写入 `build/CMakeCache.txt` 并生成构建文件（Makefile/Ninja）；构建阶段按构建文件调用编译器与链接器，只重编改动过的目标。分离目录保证：源码树干净、可同时存在多个构建目录（Debug/Release/交叉编译）、删除 `build/` 即可彻底重来、CI 可缓存构建目录。

**题 2（原理）** `PRIVATE`、`PUBLIC`、`INTERFACE` 的区别？举例说明用错的后果。

答：`PRIVATE` 只影响本 target；`PUBLIC` 影响本 target 且传递给链接它的 target；`INTERFACE` 不影响本 target，只传给依赖方（header-only 库用）。例：库的公开头文件目录必须 `PUBLIC`，否则使用方编译时报 `fatal error: xxx.hpp: No such file`；内部实现头文件应 `PRIVATE`，若误设 `PUBLIC` 会把实现细节暴露给使用方，造成耦合与编译变慢。

**题 3（工程）** 团队要把一个算法库同时用于本机调试与 ARM 板部署，如何组织 CMake？

答：顶层用 `option(BUILD_TESTING)`、`CMAKE_BUILD_TYPE` 区分配置；交叉编译用 toolchain 文件指定 `CMAKE_C_COMPILER`/`CMAKE_CXX_COMPILER`/`CMAKE_SYSROOT`/`CMAKE_FIND_ROOT_PATH`，命令 `cmake -S . -B build-arm -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64.cmake -DCMAKE_BUILD_TYPE=Release`；库用 `add_library(... SHARED)` 并在 `install` 中设置 `RUNTIME/LIBRARY/ARCHIVE` 目的地；用 `$ORIGIN` 相对 RPATH 让板端无需配置 `LD_LIBRARY_PATH`；产物用 `cpack` 打成 `.deb` 或 `.tar.gz` 交付，避免手工拷文件。

**题 4（排障）** 构建报 `undefined reference to 'pthread_create'`，如何定位与修复？

答：这是链接阶段错误，说明代码用了 pthread 但没链接线程库。① 看完整命令：`cmake --build build --verbose`，确认 `-pthread` 是否出现；② 在 CMake 中用 `find_package(Threads REQUIRED)` + `target_link_libraries(app PRIVATE Threads::Threads)`，它会加上正确的 `-pthread`；③ 若是第三方库内部用线程，检查其 imported target 是否带 `INTERFACE` 链接项；④ 修复后重跑链接，`ldd` 确认依赖；⑤ 把该错误加进 CI 的干净构建，避免只在增量构建时“碰巧能过”。

## 11. 关联

- 前置：[[03-编程与开发基础/03-C++/C++内存模型与指针]]（编译单元、目标文件与链接）
- 前置：[[03-编程与开发基础/03-C++/C++面向对象与RAII]]（库接口与头文件设计）
- 前置：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]（命令行、环境变量）
- 下游：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（`-g`/`-O2` 选项与符号）
- 下游：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（`ctest`/`pytest` 接入构建）
- 协作：[[03-编程与开发基础/04-软件开发工具/Git版本控制工作流]]（`.gitignore` 排除 `build/`）
- 跨模块：[[07-ROS与机器人仿真/00-ROS2系统教程]]（colcon 与 ament_cmake 的工作空间）

## 12. 参考资料

- CMake 官方文档："cmake-buildsystem(7)"、"find_package"，<https://cmake.org/cmake/help/latest/>，访问日期 2026-12-03。
- CMake 官方教程："A Basic Starting Point"，<https://cmake.org/cmake/help/latest/guide/tutorial/>，访问日期 2026-12-03。
- ROS 2 文档："ament_cmake"、"colcon"，<https://docs.ros.org/en/humble/>，访问日期 2026-12-03。
- 文中配置/构建输出为 CMake 3.22（Ubuntu 22.04）的典型输出，具体措辞随版本略有差异，以实际为准。
