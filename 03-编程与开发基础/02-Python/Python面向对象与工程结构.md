---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# Python 面向对象与工程结构（OOP & Project Layout）

> 把“一个 800 行的脚本”改造成可配置、可替换驱动、可被测试的软件包。

## 1. 为什么需要它

大量机器人 Python 代码是这样长出来的：先写 `test.py` 让轮子转起来，再加雷达、加相机、加建图，最后变成 1500 行、全局变量 30 个，谁都不敢改。具体症状：换一款雷达要改 5 个文件，因为串口初始化散落各处；想在仿真里跑，必须先注释掉 `import serial`；想单测一个滤波函数，发现它内部直接开串口；换台机器跑，报 `ModuleNotFoundError`；日志全是 `print`，出问题无法按级别过滤。

面向对象解决**边界**问题：谁持有硬件、谁只做计算、谁负责配置；工程结构解决**可复现**问题：包在哪、依赖是什么、怎么跑、怎么测。二者合起来才能把 demo 变成产品。

与 C++ 对比：Python 的多继承、鸭子类型、动态属性更灵活也更易失控；C++ 用接口类 + 虚函数强制契约，Python 靠**协议（Protocol）+ 类型注解 + 测试**约束。

## 2. 前置知识与边界

- 变量、引用、可变/不可变、拷贝语义。见 [[03-编程与开发基础/02-Python/Python数据类型与内存模型]]。
- 进程、环境变量、`PATH`：为什么 `activate` 后 `python` 变了。见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 接口契约、日志与可观察性的工程约定，见 [[03-编程与开发基础/00-机器人软件工程基础]]。

**不覆盖**：元类与描述符的高级用法、`asyncio` 事件循环内部、PyPI 发布流程。文中以 **Python 3.10+** 与 `pip`/`venv` 为准，不展开 Poetry/uv 的完整命令。

## 3. 直观理解

### 3.1 类是指纹模具，实例是压出的指纹

类定义“有哪些属性、能做哪些动作”，实例是运行时真正持有数据的对象。`self` 就是“这个实例自己”，Python 显式传它，是为了让你一眼看出方法在操作哪个对象。

```python
class LidarDriver:
    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self._opened = False

    def open(self) -> None:
        self._opened = True

    def read_scan(self) -> list[float]:
        if not self._opened:
            raise RuntimeError("device not opened")
        return [1.0, 2.0, 3.0]
```

`_opened` 的下划线是约定：内部状态，外部别直接改。Python 不强制私有，靠约定 + 评审。

### 3.2 组合优于继承

最常见的错误继承是 `class MyLidar(LidarDriver, Thread, Node)`：三个父类各有初始化逻辑，`super()` 顺序一错就死锁或崩溃。更好的做法是组合：

```python
class ScanPipeline:
    def __init__(self, driver, filter_fn):
        self.driver = driver          # 有一个驱动
        self.filter_fn = filter_fn    # 有一个过滤器
    def step(self):
        return self.filter_fn(self.driver.read_scan())
```

“有一个”用组合，“是一个”才用继承。真正需要继承的场合：接口多实现与异常层次。

## 4. 原理与数学

### 4.1 魔术方法：让对象接入语言

| 方法 | 触发时机 | 机器人中的用途 |
| --- | --- | --- |
| `__init__`/`__repr__` | 创建、`repr()` | 初始化状态；日志里能看懂对象 |
| `__eq__`/`__hash__` | `==`、做 dict 键 | 位姿、配置去重与缓存键 |
| `__enter__`/`__exit__` | `with` | 打开/关闭串口、文件、锁 |
| `__iter__`/`__next__` | `for` | 逐帧读数据 |
| `__call__`/`__len__` | `obj()`、`len()` | 策略对象、环形缓冲 |

`with` 最值得先掌握，它保证异常路径也释放资源：

```python
class SerialPort:
    def __enter__(self):
        self.handle = open(self.path, "rb")
        return self
    def __exit__(self, exc_type, exc, tb):
        self.handle.close()
        return False          # False 表示不吞异常
```

### 4.2 类型注解与协议

注解在运行时**不被检查**（除非 `mypy`/`pyright`），但它是契约文档与 IDE 补全依据。`Protocol` 提供结构化子类型，替换实现不需要继承：

```python
from typing import Protocol

class Lidar(Protocol):
    def read_scan(self) -> list[float]: ...

def consume(dev: Lidar) -> float:
    return sum(dev.read_scan())
```

任何有 `read_scan` 的对象都能传给 `consume`，包括测试里的假设备。这就是“可测试结构”的关键：**依赖抽象，不依赖具体驱动**。

### 4.3 工程代价

每次属性访问要走 `__dict__`（比局部变量慢数倍），每层方法调用有固定开销。经验阈值：**热路径（>1 kHz 或每帧都跑）用函数 + 局部变量 + NumPy；冷路径（配置、初始化、日志）随便用对象**。在 100 Hz 回路里每周期创建大量小对象，会显著增加延迟与 GC 压力。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A["config.json / 命令行参数"] --> B["RobotConfig (frozen dataclass)"]
    B --> C["build_driver(cfg)"]
    C --> D{"cfg.mode"}
    D -->|real| E["SerialLidar(port)"]
    D -->|sim| F["FakeLidar()"]
    E --> G["ScanPipeline(driver, filter)"]
    F --> G
    G --> H["Node: 定时器 10 Hz -> step()"]
    H --> I["日志 / 指标 / 异常处理"]
```

关键设计：**配置在边界处解析一次**，内部只传结构化对象；驱动可替换；管线不感知硬件；节点只负责时序与错误处理。

包布局（`src/` 布局能强制验证安装是否正确）：

```text
robot_app/
├── pyproject.toml
├── src/robot_app/{__init__,config,pipeline,node}.py
├── src/robot_app/drivers/{base,serial_lidar,fake_lidar}.py
└── tests/{test_pipeline,test_config}.py
```

`drivers/base.py` 放 `Protocol`，`fake_lidar.py` 是测试与仿真共用的假设备，`pipeline.py` 是纯计算（无 I/O），`node.py` 只做编排。

## 6. 工程实现

### 6.1 配置用 dataclass

```python
from dataclasses import dataclass, field

@dataclass(frozen=True)
class LidarConfig:
    port: str = "/dev/ttyUSB0"
    baud: int = 115200
    frame_id: str = "lidar_link"

@dataclass(frozen=True)
class RobotConfig:
    lidar: LidarConfig = field(default_factory=LidarConfig)
    rate_hz: float = 10.0
    mode: str = "sim"
```

`frozen=True` 让实例不可变（等效只读），可哈希、可做缓存键，也不会被下游偷偷改掉；`default_factory` 解决可变默认值问题（见 [[03-编程与开发基础/02-Python/Python数据类型与内存模型]]）。校验放在边界：

```python
import json
from pathlib import Path

def load_config(path: str) -> RobotConfig:
    cfg = RobotConfig(**json.loads(Path(path).read_text(encoding="utf-8")))
    if not 0 < cfg.rate_hz <= 1000:
        raise ValueError(f"rate_hz out of range: {cfg.rate_hz}")
    return cfg
```

坏配置在启动时报错，而不是运行 20 分钟后出怪值。

### 6.2 日志

```python
import logging

def setup_logging(level: str = "INFO") -> logging.Logger:
    logging.basicConfig(level=getattr(logging, level.upper()),
                        format="%(asctime)s %(levelname)s %(name)s %(message)s")
    return logging.getLogger("robot_app")

log = setup_logging()
log.info("start rate=%.1fHz mode=%s", 10.0, "sim")
```

`%` 惰性格式化（级别不够时不拼字符串）、`%(name)s` 带模块名、级别可配置。**不要在每个模块重复 `basicConfig`**，它只对第一次调用生效，后续调用被忽略，看起来像“配置没生效”。

### 6.3 虚拟环境与依赖

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install numpy pyyaml && pip freeze > requirements.txt
```

`python3 -m venv` 建隔离环境；`activate` 改 `PATH` 让 `python` 指向 venv；`freeze` 锁版本供复现。ROS2 场景注意：**系统 ROS 包不要装进 venv**，用 `--system-site-packages` 或只装纯 Python 依赖，否则 `rclpy` 的 C 扩展会找不到。

## 7. 实验（无硬件可复现）

【仿真验证】纯 Python，无硬件。

### 实验 A：用 Protocol + 假设备测试管线

```python
from typing import Protocol

class Lidar(Protocol):
    def read_scan(self) -> list[float]: ...

class FakeLidar:
    def __init__(self, values): self.values = values
    def read_scan(self): return list(self.values)

def median_filter(scan: list[float], k: int = 3) -> list[float]:
    if k % 2 == 0 or k <= 0:
        raise ValueError("k must be odd and positive")
    half, out = k // 2, []
    for i in range(len(scan)):
        lo, hi = max(0, i - half), min(len(scan), i + half + 1)
        out.append(sorted(scan[lo:hi])[(hi - lo) // 2])
    return out

if __name__ == "__main__":
    print(median_filter(FakeLidar([1.0, 9.0, 2.0, 3.0, 100.0]).read_scan()))
```

运行：Windows `python exp_a.py`；Linux `python3 exp_a.py`。预期 `[1.0, 2.0, 3.0, 3.0, 3.0]`。判据：`FakeLidar` 不继承任何基类却能传给使用 `Lidar` 协议的函数；`k=2` 时抛 `ValueError`。

## 8. 测试与故障排查

### 8.1 指标与判据

| 指标 | 方法 | 正常 | 异常 |
| --- | --- | --- | --- |
| 模块可导入 | `python -c "import pkg"` | 无输出 | 报错=路径/依赖问题 |
| 依赖可复现 | 干净 venv 里 `pip install -r` | 成功 | 失败=漏锁版本 |
| 循环导入 | `python -X importtime -c "import pkg"` | 正常 | `partially initialized module` |
| 启动耗时 | `-X importtime` 末行 | 与预期相符 | 突增=导入重库 |
| 日志可用 | 手动触发 WARN | 有输出且带模块名 | 无输出=未配置或被覆盖 |

### 8.2 故障树

```text
现象: 换机器/换环境跑不起来
├─ 包路径: ModuleNotFoundError -> pip install -e . 或 PYTHONPATH
├─ 依赖版本: AttributeError 出现在第三方库内部 -> 锁版本
├─ 循环导入: partially initialized -> 延迟导入或抽公共模块
├─ 解释器混用: which python 与 pip 不匹配
└─ 配置缺失: KeyError/None -> 启动时校验并 fail fast
```

### 8.3 三个真实故障模式

**故障 1：`ModuleNotFoundError: No module named 'robot_app'`**。证据：`python -c "import sys; print(sys.path)"` 里没有项目根或 `src`，`pip show robot_app` 查不到。根因：没安装，或装到了别的解释器（`pip` 与 `python` 不匹配）。修法：`python -m pip install -e .`（用 `python -m pip` 保证同一解释器），再 `which python` 确认。

**故障 2：类属性被所有实例共享**。现象：两个驱动实例读到同一份缓冲。证据：`buf = []` 写在类体里而不是 `__init__`。根因：类属性共享。修法：可变属性一律在 `__init__` 创建，或 `field(default_factory=list)`。

**故障 3：日志每条打印两次**。证据：既调了 `basicConfig`，又给 logger 加了 `StreamHandler`，且 `propagate=True` 让消息再向 root 走一遍。修法：只在一个入口配置一次；自定义时 `logger.handlers.clear()` 后再加；必要时 `logger.propagate = False`。

## 9. 常见误区

1. **“继承越多越面向对象”**：深层继承让初始化顺序、方法覆盖、测试都变复杂。优先组合；只为接口多实现与异常层次使用继承。
2. **“类型注解运行时会检查”**：不会。传错类型照样跑，直到某行报 `AttributeError`。运行时校验要在边界显式判断或用 `pydantic`。
3. **“`__init__` 里可以随便做重活”**：构造里开设备、连网络、读大文件，会让对象无法 mock，异常路径也难处理。重 I/O 放到 `open()`/`start()`。
4. **“`print` 够用了”**：无级别、无时间戳、无模块名、无法重定向与关闭。日志是可运维性的基础设施。
5. **“系统 Python 也能 pip install”**：Ubuntu 24.04 默认 PEP 668 会直接拒绝，强行安装可能破坏系统工具。每个项目一个 venv。

## 10. 自测与面试

**题 1（概念）** 类属性与实例属性的区别？把 `buf = []` 写在类体里会怎样？

答：类属性属于类对象，所有实例共享；实例属性在 `self.x = ...` 时写入实例字典，仅该实例可见。`buf = []` 会让所有实例共享同一个 list，一个实例 `append` 后其他实例都看得到，且跨测试用例污染。修法是在 `__init__` 里 `self.buf = []`，或用 `field(default_factory=list)`。

**题 2（原理）** 为什么依赖 `Protocol` 而不是继承抽象基类，能让代码更可测？

答：`Protocol` 是结构化子类型，只要对象有同名同签名的方法就满足，不需要显式继承。测试里的 `FakeLidar` 不必依赖真实驱动模块（及其 `import serial` 副作用），可以直接构造，启动快、无硬件依赖。仿真/真机替换也只改工厂函数一处。

**题 3（工程）** 给出“真机/仿真可切换”的工厂函数，并说明配置从哪来。

答：

```python
def build_lidar(cfg: RobotConfig):
    if cfg.mode == "real":
        from .drivers.serial_lidar import SerialLidar
        return SerialLidar(cfg.lidar.port, cfg.lidar.baud)
    from .drivers.fake_lidar import FakeLidar
    return FakeLidar()
```

配置由入口（`main`）从 JSON/YAML/环境变量解析一次，构造 `RobotConfig` 后向下传。要点：**延迟导入**真机库，让仿真环境不需要 `pyserial`；工厂是唯一知道“有哪些实现”的地方。

**题 4（排障）** 同事的机器报 `ImportError: cannot import name 'X' from partially initialized module`，怎么定位与修复？

答：这是循环导入：`a.py` 导入 `b.py`，`b.py` 又导入 `a.py`，此时 `a` 尚未执行完。① 看 traceback 里涉及的两个模块；② `python -X importtime -c "import a"` 看导入顺序；③ 修复：把共用部分抽到第三个模块（如 `types.py`）、把导入移到函数内（延迟导入）、或用 `if TYPE_CHECKING:` 仅为注解导入；④ 长期用 `import-linter` 之类工具禁止底层反向依赖。

## 11. 关联

- 前置：[[03-编程与开发基础/02-Python/Python数据类型与内存模型]]（引用、可变对象、默认参数）
- 前置：[[03-编程与开发基础/00-机器人软件工程基础]]（接口契约、日志、健康状态）
- 下游：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（fake、fixture、覆盖率）
- 下游：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（C++ 侧等价工程结构与 `ament_cmake`）
- 协作：[[03-编程与开发基础/04-软件开发工具/Git版本控制工作流]]（提交粒度、代码评审）
- 协作：[[03-编程与开发基础/03-C++/C++面向对象与RAII]]（接口与资源管理对照）
- 测试：[[10-机器人测试与验证/08-自动化测试/pytest与ROS2自动化测试]]（节点级测试结构）
- 跨模块：[[07-ROS与机器人仿真/03-ROS2开发/rclpy节点开发实践]]（节点类、参数、生命周期）
- 跨模块：[[05-嵌入式开发/05-驱动开发/传感器驱动开发框架]]（驱动分层与假设备）

## 12. 参考资料

- Python 官方教程 "Classes"，<https://docs.python.org/3/tutorial/classes.html>，访问日期 2026-12-03。
- `dataclasses` 文档（`field`、`frozen`、`default_factory`），<https://docs.python.org/3/library/dataclasses.html>，访问日期 2026-12-03。
- `typing.Protocol`（PEP 544），<https://peps.python.org/pep-0544/>，访问日期 2026-12-03。
- `venv` 与 PEP 668 外部管理环境，<https://docs.python.org/3/library/venv.html>、<https://peps.python.org/pep-0668/>，访问日期 2026-12-03。
- 具体发行版对 PEP 668 的实现与 `pip` 行为以官方文档为准，待核实版本细节。
