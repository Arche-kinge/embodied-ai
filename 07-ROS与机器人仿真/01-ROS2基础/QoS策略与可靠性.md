---
type: system
domain: 07-ROS与机器人仿真
level: beginner
status: active
updated: 2026-12-03
---
# QoS 策略与可靠性（QoS Policies and Reliability）

> 同一套发布订阅代码，接有线时完美、接 WiFi 就丢帧；地图只发一次，晚启动的 RViz 死活看不到。这两类问题的名字都叫 QoS。

## 1. 为什么需要它

ROS 2 把“通信质量”从代码里抽出来，变成一组可配置的策略。原因是**不同数据对“好坏”的定义完全不同**：

- 激光雷达 10 Hz 的 `/scan`：**丢一帧无所谓，但绝不能延迟**。用可靠传输 + 深队列，会把延迟越积越大，最后“看到的是 3 秒前的世界”。
- 地图 `/map`：**只发一次，但每个后来者都必须拿到**。默认的 volatile 行为永远拿不到。
- `/cmd_vel`：**必须是新值**，积压的旧指令是危险的。

没有 QoS 就只有一种行为，只能靠“改代码、加重试、加 sleep”硬凑。有了 QoS，同一份代码可以按链路配置。代价是：**配置错了不报错，只是静默收不到数据**。

与 ROS 1 对比：ROS 1 的 TCPROS 本质只有“可靠 + 队列”，UDPROS 只有“尽力而为”，没有 durability/deadline 粒度。ROS 2 能力更强，但**必须显式匹配**。

## 2. 前置知识与边界

**前置（依赖）**：话题机制见 [[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]；DDS 发现见 [[07-ROS与机器人仿真/01-ROS2基础/ROS2架构与DDS发现机制]]；网络与丢包见 [[03-编程与开发基础/01-Linux/Linux网络与系统诊断]]。

**范围**：七大 QoS 策略语义、offered vs requested 兼容判定、兼容性矩阵、传感器/地图/控制推荐配置、不匹配现象与排查。

**不适用**：DDS 重传算法与拥塞控制实现；中间件私有扩展参数。

**发行版说明**：`rclpy.qos` 预设 profile 名称、`ros2 topic echo` 的 QoS 参数随发行版变化，**以官方文档为准**；命令统一写 `ros2 ...`。

## 3. 直观理解

把 QoS 想成**寄快递选服务等级**：Reliability 选“保价必达”还是“普通件丢了不赔”；Durability 选“只送当天新件”还是“给新客户补发历史件”；History/Depth 是快递柜有 1 格还是 10 格；Deadline 是约定“每 100 ms 必到一件”；Lifespan 是“件超过 1 秒作废”；Liveliness 是“快递员定期打卡证明还活着”。

关键规则：**收件人只能要求“不高于”寄件人承诺的服务**。寄件人只承诺普通件，收件人却要求必达——这单**根本不会成立**，而且**双方都不报错**。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $S$ | 单条消息大小 | Byte |
| $f$ | 发布频率 | Hz |
| $T=1/f$ | 发布周期 | s |
| $d$ | history depth | 条 |
| $p$ | 单次传输丢包率 | 无量纲 |
| $N_{\text{tx}}$ | 可靠传输期望发送次数 | 次 |
| $T_d$ | deadline 阈值 | s |
| $\tau_l$ | liveliness 租约时长 | s |

### 4.2 可靠传输的代价

独立丢包假设下，一条消息最终送达的期望发送次数：

$$
N_{\text{tx}}=\frac{1}{1-p}
$$

- $p=0.01$ → $N_{\text{tx}}\approx1.01$，代价可忽略；$p=0.3$（弱 WiFi）→ $\approx1.43$，有效带宽降约 30%，且**重传引入随机延迟**。
- 重传与深队列叠加时，端到端延迟可达 $dT$ 量级。**高丢包 + 高频传感器 + RELIABLE + 深队列 = 延迟持续增长**，这就是“WiFi 下点云越来越旧”的机理。

### 4.3 队列延迟

$$
L_q\approx d\cdot T
$$

- 传感器 $d=1$、$T=0.1$ s → 最多 100 ms；改成 $d=20$ → 2 s，对避障是致命的。
- 工程口径：**传感器 depth 1–5，控制指令 depth 1，事件类可 10**。

### 4.4 Deadline 与 Liveliness 的判定

$$
T_d^{\text{offered}}\le T_d^{\text{requested}},\qquad \tau_l^{\text{offered}}\le \tau_l^{\text{requested}}
$$

- offered 0.1 s、requested 0.2 s → 兼容（发布比要求更频繁）；offered 0.5 s、requested 0.2 s → **不兼容**。
- 工程上先只关注 Reliability 与 Durability，Deadline/Liveliness 多用于安全关键系统。

### 4.5 兼容性判定

DDS 的规则是“**提供的质量不得低于请求的质量**”。记成一句话：**发布者是供货方，订阅者是需求方，供货标准 ≥ 需求标准才成交。**

## 5. 内部实现与数据流

### 5.1 匹配流程

```mermaid
flowchart TD
  P["Publisher 声明 offered QoS"] --> M{"QoS 兼容?"}
  S["Subscriber 声明 requested QoS"] --> M
  M -->|是| OK["建立 DataWriter-DataReader 匹配, 开始传数据"]
  M -->|否| BAD["不匹配, 不传数据"]
  BAD --> W["中间件可能打印 WARN(取决于实现)"]
  BAD --> Q["现象: 端点计数正常但无数据"]
```

关键：**端点数在 DDS 里可能仍显示 1**，因为“发现成功”和“匹配成功”是两件事，这也是最难查的地方。

### 5.2 兼容性矩阵（必须背下来）

发布端 offered（行）× 订阅端 requested（列）：

| Reliability | RELIABLE 订阅 | BEST_EFFORT 订阅 |
|---|---|---|
| **RELIABLE 发布** | ✅ 有重传 | ✅ 按需降级 |
| **BEST_EFFORT 发布** | ❌ **不兼容** | ✅ |

| Durability | TRANSIENT_LOCAL 订阅 | VOLATILE 订阅 |
|---|---|---|
| **TRANSIENT_LOCAL 发布** | ✅ 补发历史 | ✅ 只要新数据 |
| **VOLATILE 发布** | ❌ **不兼容** | ✅ |

| Deadline | requested 更严格（小） | requested 更宽松（大） |
|---|---|---|
| **offered 更严格（小）** | ✅ | ✅ |
| **offered 更宽松（大）** | ❌ | ✅ |

速记：订阅端永远不能“要求超过”发布端承诺的东西。两个经典坑：

- 雷达驱动用 BEST_EFFORT（多数驱动默认），你的节点用默认 RELIABLE → **一条也收不到**。修订阅端，别去改驱动。
- 地图发布用 TRANSIENT_LOCAL，RViz 的 Map 显示默认也是 transient local → 正常；你自写的 volatile 订阅只收**新**数据，拿不到历史。

### 5.3 参数表

| 策略 | 取值 | 作用 | 典型配置 | 影响 |
|---|---|---|---|---|
| Reliability | RELIABLE / BEST_EFFORT | 是否重传 | 传感器 BEST_EFFORT，命令 RELIABLE | 可靠↔延迟/带宽 |
| Durability | VOLATILE / TRANSIENT_LOCAL | 是否补历史 | 地图/参数 transient local | 内存与启动时序 |
| History | KEEP_LAST / KEEP_ALL | 队列策略 | 传感器 KEEP_LAST | KEEP_ALL 可能 OOM |
| Depth | 1–100 | 队列长度 | 传感器 1–5，事件 10 | 大→延迟，小→丢 |
| Deadline | 时间 | 最大允许间隔 | 控制 10–100 ms | 用于检测断流 |
| Lifespan | 时间 | 消息有效期 | 命令 100 ms | 过期自动丢弃 |
| Liveliness | AUTOMATIC / MANUAL_BY_* | 存活检测 | 默认 AUTOMATIC | 影响故障检测速度 |

## 6. 工程实现

### 6.1 显式 QoS 配置（rclpy）

```python
# qos_demo.py
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       DurabilityPolicy, HistoryPolicy)
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
MAP_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)

class QosDemo(Node):
    def __init__(self):
        super().__init__('qos_demo')
        self.create_subscription(LaserScan, '/scan', self.on_scan, SENSOR_QOS)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.get_logger().info('qos_demo started')

    def on_scan(self, msg: LaserScan):
        self.get_logger().info(f'ranges={len(msg.ranges)}',
                               throttle_duration_sec=2.0)

    def on_map(self, msg: OccupancyGrid):
        self.get_logger().info(f'map {msg.info.width}x{msg.info.height}')

def main():
    rclpy.init(); node = QosDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
```

逐项解释：`BEST_EFFORT` 不重传，丢掉就丢掉，传感器用它避免延迟抖动；`TRANSIENT_LOCAL` 让发布端保留最后 depth 条，**新订阅者一连上就收到**；`depth=1` 只留最新一条；`throttle_duration_sec=2.0` 做日志限流，避免高频回调打满磁盘（高频话题调试必备）。

### 6.2 命令行验证

```bash
ros2 topic info /scan -v
ros2 topic echo /scan --qos-reliability best_effort --once
ros2 topic echo /map --qos-durability transient_local --once
ros2 topic hz /scan --qos-reliability best_effort
```

- `info -v` 列出每个端点的 QoS，**先看这里再改代码**。
- `--qos-reliability` / `--qos-durability` 让工具用与你节点相同的 QoS 去订阅：工具能收到而你的节点收不到 → 问题一定在你的 QoS 声明。

### 6.3 不匹配时的真实报错

Fast DDS 发现到不兼容端点时常打印（**原文形态，措辞随实现与版本变化**）：

```
[WARN] ... New subscription discovered on topic '/scan', requesting incompatible QoS.
No messages will be sent to it. Last incompatible policy: RELIABILITY
```

`Last incompatible policy: RELIABILITY` 直接指出哪一项不匹配。但很多情况下**这条日志不会出现**（取决于实现与日志级别），仍要主动用 `-v` 检查。

### 6.4 常用组合与落地

| 数据 | Reliability | Durability | Depth | 理由 |
|---|---|---|---|---|
| `/scan`、`/imu`、图像 | BEST_EFFORT | VOLATILE | 1–5 | 新鲜度优先 |
| `/cmd_vel` | RELIABLE | VOLATILE | 1 | 要最新，不要积压 |
| `/map`、`/robot_description` | RELIABLE | TRANSIENT_LOCAL | 1 | 后启动者也要 |
| `/parameter_events` | RELIABLE | VOLATILE | 默认 | 事件不能丢 |

落地：多机 WiFi 下传感器统一 BEST_EFFORT + depth 1；ros2_control 状态接口受实时约束，通常走进程内通信而非网络（见 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2组件与进程内通信]]）；Nav2 的 `/map` 必须 transient local，否则代价地图层是空的。

## 7. 实验（无硬件可复现）

**【仿真验证】QoS 不匹配复现（核心实验）**

- 目标：亲手制造并修复一次“收不到数据”。
- 步骤：终端 1 用 BEST_EFFORT 发布；终端 2 用默认 RELIABLE 订阅；终端 3 用 `ros2 topic echo --qos-reliability best_effort` 做对照。
- 预期：终端 2 **无输出**，终端 3 **有输出**。
- 判据：把终端 2 改为 BEST_EFFORT 后恢复。停止：三端 `Ctrl+C`。

**【仿真验证】TRANSIENT_LOCAL 实验**：用 TRANSIENT_LOCAL + depth 1 发布一条地图，隔 10 秒再启动订阅者；预期立刻收到历史消息。把发布端改为 VOLATILE，晚启动者收不到任何数据。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| 匹配率 | 匹配端点数/期望端点数 | 100% | QoS 不兼容 |
| 丢帧率 | 1-收到/应发 | 传感器可容忍，命令不允许 | 链路差或 depth 小 |
| 延迟增长斜率 | 延迟对时间导数 | ≈0 | >0 说明不稳定（生产>消费） |
| deadline 违约率 | 超时次数/总周期 | 0 | 断流或负载过高 |

### 8.2 三个真实故障模式

**故障 1：雷达话题有发布者，订阅者收不到。** RViz 显示 `No messages received`，终端可能有 `incompatible QoS ... RELIABILITY`。根因：驱动 BEST_EFFORT、订阅端默认 RELIABLE。证据：`ros2 topic info /scan -v` 两端 Reliability 不一致。处理：订阅端改 BEST_EFFORT，**不要去改驱动**（会牺牲实时性）。

**故障 2：RViz 启动时地图空白，动一下才有。** 根因：发布端 VOLATILE + depth 1，只发一次，晚订阅者错过。证据：`ros2 topic info /map -v` 看 durability。处理：发布端改 TRANSIENT_LOCAL；靠“先起 RViz”是不可靠的编排。

**故障 3：WiFi 下控制延迟越来越大。** 根因：`/cmd_vel` 用 RELIABLE + depth 10，弱网重传与排队叠加。证据：抓包看重传，`hz` 正常但延迟增长。处理：depth=1；必要时 BEST_EFFORT + 超时即停的安全策略。

**排查顺序**：① `topic info <topic> -v`；② 比对两端可靠性/持久性/截止时间；③ 用工具以相同 QoS 复现；④ 查 `incompatible QoS` 警告；⑤ 才怀疑“没发数据”或网络。

## 9. 常见误区

1. **“QoS 是高级功能，初学者不用管。”** 错。默认值就是一套 QoS 选择，而默认 RELIABLE 与传感器常见配置不兼容。
2. **“发布端改 RELIABLE 最保险。”** 错。高频传感器在弱网下会引入延迟与重传风暴。
3. **“端点计数 1 就说明通了。”** 错。计数反映发现，不反映匹配。
4. **“depth 越大越不容易丢。”** 错。只是把丢数据换成延迟，且延迟会累积。
5. **“transient local 内存会一直涨。”** 不一定。按 depth 保留，depth=1 只留一条；KEEP_ALL + 大 depth 才会涨。

## 10. 自测与面试

**概念题**：offered 与 requested 分别属于谁，规则是什么？答：offered 是发布端承诺的能力，requested 是订阅端提出的要求；提供的不得低于要求的，否则不建立匹配。

**原理题**：为什么传感器推荐 BEST_EFFORT + depth 1？答：传感器价值在“新鲜”，BEST_EFFORT 避免重传造成的延迟抖动，depth 1 保证消费最新帧；丢帧由下游算法容忍。

**工程题**：地图如何配置让后启动模块也拿到？答：RELIABLE + TRANSIENT_LOCAL + KEEP_LAST depth 1，且订阅端也声明 TRANSIENT_LOCAL 才拿得到历史。

**排障题**：名字和类型都对却收不到数据，检查什么？答：`topic info -v` 比对各端点 QoS → 用工具以相同 QoS echo → 看有无 incompatible 警告 → 确认发布端真在 publish → 确认同域同中间件 → 查是否被 lifespan/deadline 丢弃。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]、[[07-ROS与机器人仿真/01-ROS2基础/ROS2架构与DDS发现机制]]
- 下游：[[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]、[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]
- 协作：[[07-ROS与机器人仿真/02-ROS2进阶/ROS2组件与进程内通信]]
- 应用：[[08-感知、定位与导航/07-路径规划与导航/Costmap代价地图]]
- 测试：[[10-机器人测试与验证/03-性能测试/精度延迟与吞吐测试]]

## 12. 参考资料

- ROS 2 官方文档：Quality of Service 概念与 QoS 设置教程：https://docs.ros.org/en/rolling/ ，访问日期 2026-12-03
- ROS 2 官方文档：QoS 兼容性说明（Publisher/Subscriber 匹配规则）：https://docs.ros.org/en/rolling/Concepts/ ，访问日期 2026-12-03
- OMG DDS 规范：QoS 策略定义（RELIABLE/DURABILITY 等语义的权威来源）：https://www.omg.org/spec/DDS/ ，访问日期 2026-12-03
- `rclpy.qos` API：https://docs.ros.org/en/rolling/p/rclpy/ ，访问日期 2026-12-03
- 说明：预设 profile 取值与默认 QoS 随发行版/中间件变化，**以官方文档为准**。
