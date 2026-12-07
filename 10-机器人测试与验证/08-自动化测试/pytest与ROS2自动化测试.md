---
type: test
domain: 10-机器人测试与验证
level: intermediate
status: active
updated: 2026-12-03
---

# pytest 与 ROS2 自动化测试

> 把"起节点、敲命令、肉眼看 RViz"的人工验证，变成一条命令可重复执行、结果可判定、失败可定位的自动化测试。

## 1. 为什么需要它

### 1.1 失败场景

你写完里程计节点，人工验证：起仿真 → 遥控 → 看 `/odom` → "数值差不多对"。三个月后改了轮距参数，再跑一次，"车还能动"，合并。上线后机器人在 20 m 走廊累计偏差 3 m。

问题不在"没测"，而在：判据是"看起来对"（无数值阈值）、过程不可重复、单次成本 5 min 所以一周才跑一次、失败后不知道是参数还是时间戳。自动化测试要解决的就是这四件事：判据显式化、过程脚本化、执行低成本、失败可归因。

### 1.2 与"写个脚本跑一下"的区别

| 维度 | 一次性脚本 | pytest 测试 |
|---|---|---|
| 结果判定 | 人看输出 | 断言自动判定 pass/fail |
| 失败信息 | 无 | 断言表达式 + 实际值 + 调用栈 |
| 前置环境 | 手动起节点 | fixture 自动建立与清理 |
| 执行入口 | `python test.py` | `pytest` / `colcon test` |
| 报告 | 无 | JUnit XML、覆盖率 |

关键差别是**可判定性**：没有明确通过条件的脚本只是调试工具。

### 1.3 ROS2 场景的特殊困难

普通函数是"输入→输出"，ROS2 节点不是：异步（发出去不知道何时收到）、分布式（多进程经 DDS 通信，启动要时间）、有状态（TF、参数、生命周期）、依赖时间（`use_sim_time`、定时器、超时）。所以 ROS2 测试的核心难点不是写断言，而是**建立确定的时序**。

## 2. 前置知识与边界

前置（依赖）：

- Python 语法、异常、导入：[[03-编程与开发基础/02-Python/Python面向对象与工程结构]]
- 测试金字塔、断言、mock：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]
- ROS2 节点/话题/参数：[[07-ROS与机器人仿真/01-ROS2基础/节点生命周期与执行器]]、[[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]
- colcon 与包结构：[[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]
- launch 结构：[[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]

边界：本篇覆盖单个/多个节点的接口测试、话题数据、TF、launch 集成、bag 回放回归；不覆盖需要真实硬件时序的测试（电机电流环 1 kHz）、主观视觉质量、长时老化（见 [[10-机器人测试与验证/04-稳定性与可靠性/长时间稳定性与可靠性测试]]）。默认环境 Ubuntu 22.04 + ROS2 Humble + Python 3.10（版本以官方文档为准）。

## 3. 直观理解

把测试想成体检：**pytest 是体检流程单**（查哪几项、正常范围、异常怎么记），**fixture 是体检设备**（先准备、用完收），**断言是正常范围**（`abs(err)<0.02` 就是"误差超 2 cm 不合格"），**conftest.py 是公共设备间**（全院共用，不用每间诊室都买）。

手算一例说明"为什么必须等"：节点每 100 ms 发一次 `/odom`，测试在 `t=0` 启动，`t=50 ms` 就读。节点启动（进程 + DDS 发现 + 匹配）典型 0.2–2 s，`sleep(0.1)` 读到空列表 → 测试失败但代码是对的（**假失败**）。反之 `sleep(10)` 必成功但 100 个用例要 1000 s。正解是**轮询直到条件满足或超时**。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $x_k$ | 第 $k$ 次采样的待测量（如里程计 x） | m |
| $\hat{x}_k$ | 参考值（解析解或高精度设备） | m |
| $e_k=x_k-\hat{x}_k$ | 第 $k$ 个样本误差 | m |
| $\bar e$ | 平均误差（系统偏差 bias） | m |
| $\sigma_e$ | 误差标准差（随机波动） | m |
| $T,\Delta t$ | 超时上限、轮询间隔 | s |

### 4.2 判据公式

$$\bar e=\frac{1}{n}\sum_{k=1}^{n}e_k,\qquad \sigma_e=\sqrt{\frac{1}{n-1}\sum_{k=1}^{n}(e_k-\bar e)^2}$$

$\bar e$ 反映**系统误差**（总往一个方向偏 → 轮距/轮径/尺度参数问题）；$\sigma_e$ 反映**随机误差**（乱跳 → 噪声、时间戳抖动、丢帧）。通过判据两条都要满足：$|\bar e|\le\tau_{\text{bias}}$ 且 $\sigma_e\le\tau_{\text{std}}$。

**为什么不用最大值**：单个离群点（一次 DDS 卡顿）就能让 max 爆掉，导致频繁假失败。要关心最坏情况时用 95 分位：排序后取第 $0.95n$ 个值。**样本量**：标准误 $\sigma_e/\sqrt n$ 要小于 $\sigma_e$ 的 10%，需 $n\ge100$，这直接决定"至少采多少点"。

### 4.3 轮询的期望等待

$$E[T_{\text{wait}}]\approx \frac{\Delta t}{2}+T_{\text{setup}}$$

$T_{\text{setup}}$ 是节点就绪时间（含 DDS 发现），是主要项。取 $\Delta t=0.05$ s、$T_{\text{setup}}=2$ s，总等待约 2.03 s，远小于固定 `sleep(10)`。轮询既确定又快。

## 5. 内部实现与数据流

### 5.1 执行模型

```mermaid
flowchart TD
    A[pytest 收集 test_*.py] --> B[生成用例]
    B --> C{有 fixture 参数?}
    C -->|是| D[解析 fixture 依赖图]
    D --> F[setup 建立资源]
    F --> G[执行测试函数]
    G --> H[断言判定 pass/fail]
    H --> I[teardown 释放资源]
    C -->|否| G
    I --> J[生成 JUnit XML]
```

1. **收集**：默认匹配 `test_*.py` / `*_test.py`，函数名 `test_` 开头；文件名不对就"0 collected"，这是最常见的困惑。
2. **fixture 依赖图**：按参数名递归解析，yield 前为 setup、后为 teardown，可互相依赖（DAG）。
3. **teardown 保证执行**：断言失败也会跑 yield 之后的清理；单用例失败不影响后续，但 session fixture 崩溃会污染全局。

### 5.2 测试分层

| 层 | 被测对象 | 手段 | 耗时 |
|---|---|---|---|
| L1 纯逻辑 | 运动学、坐标转换、滤波 | 纯 pytest，无 ROS | <0.1 s |
| L2 节点接口 | 单节点话题/服务 | rclpy + fixture | 1–5 s |
| L3 集成 | 多节点 launch | `launch_testing` | 10–60 s |
| L4 回放回归 | 整系统吃 bag | `ros2 bag play` + 断言 | 30–300 s |

L1 应占 70% 以上：快且稳。把逻辑从回调里抽成纯函数，是让测试变便宜的根本手段。

### 5.3 关键参数

| 参数 | 作用 | 典型值 | 调大/调小影响 |
|---|---|---|---|
| `timeout` | 用例总超时 | 5–30 s | 小：快暴露挂死但慢机假失败；大：CI 变慢 |
| `poll_interval` | 轮询间隔 | 0.02–0.1 s | 小：响应快但 CPU 高；大：等待变长 |
| `n_samples` | 断言样本数 | ≥100 | 小：统计不可信；大：耗时线性增 |

## 6. 工程实现

### 6.1 L1：抽成纯函数再测

坏做法：积分写在回调里，只能起节点才测。好做法：抽为 `diff_drive.py`。

```python
import math

def integrate_odom(x, y, th, v, w, dt):
    """差速底盘位姿积分（中点法）。输入位姿+线速度 v(m/s)+角速度 w(rad/s)+周期 dt(s)。"""
    if dt <= 0:
        raise ValueError("dt must be positive")
    d_mid = th + 0.5 * w * dt              # 取区间中点航向，二阶精度
    return (x + v * dt * math.cos(d_mid),
            y + v * dt * math.sin(d_mid),
            th + w * dt)
```

- `d_mid`：直接用 `th` 是一阶欧拉；取中点等价于中点法，`w=0` 时退化为直线，符合直觉。
- `x + v*dt*cos(d_mid)`：沿中点航向前进弧长。精确圆弧解差异为 $O((w\,dt)^3)$，10 ms 周期下可忽略。
- `raise ValueError`：负 `dt` 会积分倒退，是调用方错误，应立刻炸而不是静默算错。

```python
# test_diff_drive.py
import math, pytest
from diff_drive import integrate_odom

def test_straight_line_exact():
    x, y, th = integrate_odom(0.0, 0.0, 0.0, 1.0, 0.0, 1.0)
    assert x == pytest.approx(1.0, abs=1e-9)   # 直线无离散化误差，容差可到 1e-9
    assert y == pytest.approx(0.0, abs=1e-9)

def test_full_circle_returns_to_start():
    x, y, th, dt = 0.0, 0.0, 0.0, 0.001
    for _ in range(1000):                       # v=1, w=2π => 半径 1/(2π)，1 s 转一圈
        x, y, th = integrate_odom(x, y, th, 1.0, 2 * math.pi, dt)
    assert math.hypot(x, y) < 2e-3              # 离散化误差允许 2 mm
    assert th == pytest.approx(2 * math.pi, abs=1e-6)

@pytest.mark.parametrize("bad_dt", [0.0, -0.01])
def test_reject_non_positive_dt(bad_dt):
    with pytest.raises(ValueError):
        integrate_odom(0, 0, 0, 1, 0, bad_dt)
```

第一条用**解析解**做参考（直线无离散化误差，容差可极紧）；第二条用**闭合性**做参考（转一圈必回起点，不需要真值，误差随步数平方下降）；`parametrize` 把两种非法输入展开成两个独立用例，失败时能区分。

### 6.2 L2：rclpy + fixture 与"自旋直到"工具

```python
# conftest.py
import pytest, rclpy
from rclpy.node import Node

@pytest.fixture(scope="session")
def ros_context():
    rclpy.init()          # 整个会话只初始化一次
    yield
    rclpy.shutdown()

@pytest.fixture
def node(ros_context):
    n = Node("test_probe")
    yield n               # 交给测试函数
    n.destroy_node()      # 断言失败也会执行

# test_odom_topic.py
def spin_until(node, predicate, timeout=5.0, interval=0.05):
    """自旋直到条件成立；超时抛 TimeoutError。"""
    import time, rclpy
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=interval)   # 不 spin 永远收不到消息
        if predicate():
            return True
    raise TimeoutError(f"condition not met in {timeout}s")

def test_odom_published(node):
    from nav_msgs.msg import Odometry
    msgs = []
    sub = node.create_subscription(Odometry, "/odom", msgs.append, 10)
    try:
        spin_until(node, lambda: len(msgs) >= 10, timeout=10.0)
    finally:
        node.destroy_subscription(sub)
    assert msgs[0].header.frame_id == "odom"     # TF 树错误最高发的断言
```

`spin_until` 是整套测试的地基：`spin_once` 让回调有机会执行，谓词判断条件，两者缺一不可（90% 的新手失败源于忘记自旋）。用 `time.monotonic()` 而非 `time.time()`，避免 NTP 跳变破坏超时计算。`try/finally` 保证订阅销毁，防止残留回调污染后续用例。

### 6.3 L3：launch_testing 与运行命令

```python
# test_odom_launch.py
import launch, launch_ros.actions, launch_testing.actions, pytest

def generate_test_description():
    odom = launch_ros.actions.Node(
        package="my_robot", executable="odom_node",
        parameters=[{"wheel_separation": 0.5, "publish_rate": 50.0}],
        output="screen")
    return (launch.LaunchDescription([odom, launch_testing.actions.ReadyToTest()]),
            {"odom_node": odom})
```

`ReadyToTest()` 表示"前置节点已就绪，可以开测"；返回的字典会作为 fixture 注入测试函数（可用 `odom_node.process` 查进程存活）。参数在 launch 里显式写死，测试才能独立于外部 YAML。

```bash
colcon test --packages-select my_robot --event-handlers console_direct+
colcon test-result --verbose      # 必须看这个，colcon test 退出码可能为 0 而用例已失败
```

落地清单（示例项目）：`test_kinematics.py` 30 例 <1 s；`test_odom_publisher.py` 3 例 5 s；`test_tf_chain.py` 2 例 8 s；`test_launch_nav.py` 1 例 90 s。前三组进每次提交的快速门禁，最后一组进夜间回归——分层是为了"快反馈"与"全覆盘"不互相拖累。

## 7. 实验（无硬件可复现）

**目标**：无 ROS2 环境也能复现"轮询等待 + 统计判据 + 失败定位"的完整骨架。**类型**：【仿真验证】（线程模拟假节点）。**环境**：Python 3.10 + `pip install pytest`。

**步骤**：①建 `demo/`，写 `fake_pub.py`：线程每 0.05 s 追加一个带噪声的里程计值，用随机 `sleep` 模拟 DDS 延迟；②`conftest.py` 提供 `fake_node` fixture，负责启停线程；③`test_odom_stats.py` 按 §4.2 算 $\bar e,\sigma_e$，阈值 $\tau_{\text{bias}}=0.02$、$\tau_{\text{std}}=0.01$；④`python -m pytest demo -v`；⑤把噪声放大 10 倍重跑；⑥把 `timeout` 改成 0.01 s 重跑。

**预期**：④全 pass，<2 s；⑤`AssertionError: sigma_e=0.10 > 0.01`；⑥`TimeoutError: condition not met in 0.01s`。**判据**：三次结果一致，且⑤能只从报错判断是随机误差而非系统偏差。**停止**：`Ctrl+C`，假节点为 daemon 线程，无残留进程。

## 8. 测试与故障排查

| 指标 | 公式 | 正常 | 异常含义 |
|---|---|---|---|
| 用例通过率 | 通过/总数 | 100% | 有回归 |
| 假失败率 | 重跑变通过/总失败 | <5% | 等待策略有问题 |
| 单用例耗时 | 端到端 | L1<0.1 s，L2<5 s | 有固定 sleep |
| 行覆盖率 | 已执行/可执行 | 核心算法 ≥80% | 分支没测到 |

故障树：用例失败 → 单独跑能过？（顺序/隔离问题：fixture 作用域过大、`ROS_DOMAIN_ID` 未隔离）→ 不能过看报错：TimeoutError 多为话题名/QoS 不匹配或节点没起；数值型 AssertionError 多为 frame_id 拼错、`use_sim_time` 未设、参数没传进去。

**故障 1：测试收不到话题，但 `ros2 topic echo` 正常。** 证据：`len(msgs)==0`，命令行可见。根因：QoS 不匹配（发布端 `BEST_EFFORT`，订阅端默认 `RELIABLE`），DDS 直接不投递且不报错。验证：`ros2 topic info /scan --verbose` 看两端 QoS。修复：订阅端用 `qos_profile_sensor_data`，见 [[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]。

**故障 2：CI 必失败、本地必过。** 证据：本地 2 s 过，CI 在 10 s 报 TimeoutError。根因：CI 冷启动 + 弱 CPU，就绪时间超过固定 sleep；或容器禁多播导致 DDS 发现失败。验证：CI 里打印 `ros2 node list` 与时间戳，把超时调到 30 s 试探。修复：改条件轮询、独立 `ROS_DOMAIN_ID`、必要时换 `rmw_cyclonedds`。

**故障 3：单测全过，集成偶发失败（约 1/20）。** 证据：失败时 `/odom` 的 `header.stamp` 回退。根因：节点混用 `get_clock().now()` 与 `time.time()`，仿真时间与系统时间交叉。验证：断言 stamp 单调递增并打印前后两帧。修复：统一节点时钟，测试显式设 `use_sim_time` 并发布 `/clock`。

## 9. 常见误区

1. **"`sleep` 一下更稳"** —— 快机上浪费、慢机上失败，是 flaky 头号来源；应轮询可观测条件 + 超时上限。
2. **"覆盖率越高越好"** —— 覆盖率是"没测到的代码"探测器，不是目标；100% 覆盖仍可能漏掉时序与 QoS 问题。
3. **"集成测试越多越可靠"** —— 慢且脆，数量应服从金字塔，逻辑下沉为纯函数。
4. **"失败了重跑一次"** —— 掩盖竞态，把确定故障变概率故障；测试代码的错误还会提供虚假安全感。

## 10. 自测与面试

**题 1（概念）**：fixture 用 `yield` 而非 `return` 的好处？
答：`return` 交出值后函数即结束，清理无处安放。`yield` 把函数切成两段：之前是 setup，yield 的值给测试函数，测试结束（无论成败）后继续执行 yield 之后的 teardown。这样申请与释放写在一起不易遗漏，还能做"测试前后都断言"（如检查内存未增长）。

**题 2（原理）**：为什么"轮询+超时"优于固定 sleep？给定量理由。
答：固定 `T_s` 必须取最坏情况；设就绪时间均值 0.5 s、尾部 5 s，取 `T_s=5` s 则平均浪费约 4.5 s/用例。轮询期望等待 $\Delta t/2+T_{\text{setup}}$，$\Delta t=0.05$ 时约 0.53 s，省约 90%，且超时能立刻报告"等了多久、条件是什么"。代价可忽略：`spin_once(timeout_sec=0.05)` 是阻塞的，几乎不占 CPU。

**题 3（工程）**：给"发布 `/odom` 的节点"设计 3 条断言并说明各抓什么 bug。
答：①频率：1 s 内 ≥45 条（目标 50 Hz），抓定时器没起、回调阻塞；②坐标系：`frame_id=="odom"`、`child_frame_id=="base_link"`，抓 TF 树错误（导航失效最常见原因）；③一致性：静止时 `twist.linear.x` 均值绝对值 <1e-3，抓零漂、符号错、单位错。三条分别覆盖"有没有/对不对/准不准"。

**题 4（排障）**：launch_testing 在 CI 稳定 `TimeoutError: /odom not received in 10s`，本地正常。排查顺序？
答：先证伪环境，再证伪配置，最后怀疑代码。证据一：launch 日志与 `ros2 node list` 快照，排除"节点没起"。证据二：`ros2 topic info --verbose` 的 QoS 与订阅者数，排除 QoS 不匹配（CI 可能加载了不同参数）。证据三：`use_sim_time` 与 `/clock` 是否存在，排除仿真时间不推进导致定时器不触发。三者正常再看 CPU 负载、容器多播、`ROS_DOMAIN_ID` 与并行 job 冲突。

## 11. 关联

- 前置：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（金字塔与断言基础）
- 前置：[[07-ROS与机器人仿真/03-ROS2开发/rclpy节点开发实践]]（节点类与回调结构）
- 前置：[[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]（launch_testing 的启动描述）
- 协作：[[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]（测试失败高频原因）
- 下游：[[10-机器人测试与验证/08-自动化测试/CI持续集成与回归]]（本篇用例是流水线的输入）
- 下游：[[10-机器人测试与验证/07-日志与故障排查/ROS2日志与rosbag分析]]（失败后如何取证）
- 测试：[[10-机器人测试与验证/02-功能测试/功能测试与场景测试方法]]（用例从哪来）
- 测试：[[10-机器人测试与验证/06-系统集成测试/系统集成与端到端测试]]（L3/L4 的上层组织）
- 跨模块：[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]（回放式回归的数据源）

## 12. 参考资料

- pytest 官方文档，https://docs.pytest.org/en/stable/ ，访问日期 2026-12-03
- ROS2 教程 "Writing Basic Tests with Python"，https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-Basic-Tests.html ，访问日期 2026-12-03
- launch_testing，https://github.com/ros2/launch/tree/rolling/launch_testing ，访问日期 2026-12-03
- 文中耗时为量级估计，随机器与 DDS 实现变化（【合理推断】）；API 签名以官方文档为准。
