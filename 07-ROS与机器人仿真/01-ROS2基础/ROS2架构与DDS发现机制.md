---
type: system
domain: 07-ROS与机器人仿真
level: beginner
status: active
updated: 2026-12-03
---
# ROS2 架构与 DDS 发现机制（ROS 2 Architecture and DDS Discovery）

> 解决一个问题：两个从没互相配置过的程序，凭什么一启动就能自动找到对方并开始传数据？

## 1. 为什么需要它

你开一个终端 `ros2 run demo_nodes_cpp talker`，再开一个终端 `ros2 run demo_nodes_py listener`，屏幕立刻出现 `I heard: [Hello World: 1]`。**你没告诉 listener 去哪里找 talker**——这就是自动发现。

没有自动发现会怎样：① 每加一个节点就要手工维护“谁连谁”的配置表，节点从 3 涨到 30 时变成意大利面；② 多机场景（机器人主机 + 遥控笔记本 + 算力盒）换一台机器就要改配置；③ 节点崩溃重启后连接要人工重建，长稳测试无法自动化。

与 ROS 1 的区别：ROS 1 用中心化 `roscore`（Master）登记名字与连接信息，所有节点启动时向 Master 注册，Master 挂了全网瘫痪；ROS 2 改用 DDS 去中心化发现，没有 Master。这不是换通信库，而是**架构从“有中心”变成“无中心”**，直接决定多机部署与容错的做法。

## 2. 前置知识与边界

**前置（依赖）**：网络基础（IP、端口、组播、防火墙）见 [[03-编程与开发基础/01-Linux/Linux网络与系统诊断]]；进程与线程见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]；ROS 2 全局概念见 [[07-ROS与机器人仿真/00-ROS2系统教程]]。

**范围**：分层结构、DDS 域与发现流程、`ROS_DOMAIN_ID`、多机通信、`ros2 daemon`、与 ROS 1 对比、发现类故障排查。

**不适用**：RTPS 报文格式、QoS 策略细节（见 [[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]）、实时内核调优。

**发行版说明**：默认中间件、`ros2` 子命令细节、参数名随发行版变化，**一律以官方文档为准**；命令统一写 `ros2 ...`。

## 3. 直观理解

把 DDS 发现想成“小区业主群”：① 你搬进来先在公告栏贴条“3 栋 502 住着张三”（**SPDP**，参与者发现）；② 邻居来敲门交换“我家里有什么家具”（**SEDP**，端点发现：话题、类型、QoS）；③ 双方发现“你卖菜我要菜”，建立直达送货通道（DataWriter → DataReader）；④ 你被 `kill -9` 没打招呼，邻居要等租约超时才知道你走了。

关键点：前两步只交换**元数据**，第三步才传数据。所以“`ros2 topic list` 能看到话题”只说明元数据交换成功，**不代表数据能到达**——这是最常见的误判。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位/取值 |
|---|---|---|
| $N$ | 同一 DDS 域内 Participant 数量 | 个 |
| $B_{\text{disc}}$ | 每对 Participant 交换的元数据量 | Byte |
| $D$ | `ROS_DOMAIN_ID` | 整数，0–101 为官方推荐区间 |

### 4.2 分层架构

```mermaid
flowchart TD
  A["用户代码 rclpy / rclcpp"] --> B["rcl（C 核心，各语言共用）"]
  B --> C["rmw（中间件抽象接口）"]
  C --> D["DDS/RTPS 实现"]
  D --> E["UDP / 共享内存"]
  E --> F["操作系统网络栈"]
```

- **rclpy / rclcpp**：语言绑定，提供 Node、Publisher、Executor 等接口。
- **rcl**：语言无关核心，保证 Python 与 C++ 行为一致。
- **rmw**：C 函数指针表（如 `rmw_publish`），换中间件只换这一层。
- **DDS**：真正做发现、序列化、可靠传输与 QoS 实现。

工程事实：**同一个程序换 `RMW_IMPLEMENTATION` 就能换底层中间件**，但 QoS 语义与发现行为可能随之变化。

### 4.3 域（Domain）与端口

DDS 用 `domainId` 隔离“互不相干的世界”。两个进程域号不同，即使同机同网段也**永远发现不到对方**。端口由域号算出（RTPS 约定）：

$$
P_{\text{base}} = 7400 + 250 \times D
$$

- $7400$：DDS 端口基准值（约定）；$250$：每域预留端口块大小（约定）；$D$：域号。
- $D=0$ → 7400；$D=30$ → 14900。故域号不能无限大，官方推荐 0–101，上限受端口计算限制（约 232），**以官方文档为准**。

### 4.4 发现消息量级

$$
M_{\text{disc}} \approx N(N-1)\,B_{\text{disc}}
$$

- 发现开销是 $O(N^2)$：$N=5$ 可忽略，$N=200$（大型仿真/集群）时表现为“启动慢、CPU 高、话题时有时无”。
- 工程结论：节点多时优先用组合节点减少 Participant 数量（见 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2组件与进程内通信]]），而不是加带宽。

### 4.5 发现的两个阶段

| 阶段 | 名称 | 做什么 | 失败表现 |
|---|---|---|---|
| 1 | SPDP | 周期组播公告“我存在”及 locator | 完全互相看不见，`ros2 node list` 空 |
| 2 | SEDP | 点对点交换端点及 QoS | 看得见节点，看不见话题/类型 |

## 5. 内部实现与数据流

### 5.1 启动时序

```mermaid
sequenceDiagram
  participant U as 用户终端
  participant DM as ros2 daemon
  participant N1 as talker
  participant N2 as listener
  U->>DM: ros2 topic list
  Note over DM: 守护进程自己也是一个 Participant
  DM-->>U: [/chatter, /parameter_events, /rosout]
  N1->>N2: SPDP 组播公告
  N2->>N1: SPDP 回应 + SEDP 交换端点
  N1->>N2: 建立 DataWriter→DataReader, 周期发布
  Note over DM: 缓存有延迟, 新节点可能滞后出现
```

### 5.2 关键环境变量

| 变量 | 作用 | 典型值 | 影响 |
|---|---|---|---|
| `ROS_DOMAIN_ID` | 选择 DDS 域 | 0–101 团队统一 | 不一致则完全隔离（第一大原因） |
| `ROS_LOCALHOST_ONLY` | 只本机回环通信 | `0`/`1` | `1` 时多机失效，可绕开组播限制 |
| `RMW_IMPLEMENTATION` | 指定中间件 | 如 `rmw_fastrtps_cpp` | 换实现改变发现行为，须全网络统一 |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | 发现范围 | 依发行版文档 | 越小越省流量，多机需放到子网级 |
| `ROS_STATIC_PEERS` | 静态对端列表 | 逗号分隔 IP | 组播被阻断时的兜底手段 |

`ROS_LOCALHOST_ONLY=1` 不是“禁止网络”，而是把 locator 限制为 `127.0.0.1`，因此**同机跨容器也可能互相看不见**（容器各有回环）。`ROS_STATIC_PEERS` 绕过组播直接单播打招呼，正常网络下留着会拖慢启动。

守护进程缓存会造成“节点起来了但列表是空的”：`ros2 daemon stop` 后重试即可，这是工具层现象而非通信故障。

## 6. 工程实现

### 6.1 最小可运行：两个节点

```bash
# 终端 1
ros2 run demo_nodes_cpp talker
# 终端 2
ros2 run demo_nodes_py listener
```

- `ros2 run <包名> <可执行名>`：从已 source 的环境里找可执行文件并运行。
- talker 发布 `/chatter`（`std_msgs/msg/String`），listener 订阅同名话题。

### 6.2 观察“谁和谁连上了”

```bash
ros2 node list
ros2 node info /talker
ros2 topic info /chatter -v
```

- `ros2 node list` 为空 = **发现失败**，不是“没节点”。
- `ros2 node info` 列出发布者/订阅者/服务/Action 及端点 QoS。
- `ros2 topic info -v` 的 `Publisher count` / `Subscription count` 才是“有没有配上”的依据。

预期输出（形态，字段以发行版为准）：

```
Type: std_msgs/msg/String
Publisher count: 1
Subscription count: 1
QoS profile: Reliability: RELIABLE / History (Depth): KEEP_LAST (10)
```

### 6.3 多机配置模板

```bash
export ROS_DOMAIN_ID=42          # 两台必须相同
export ROS_LOCALHOST_ONLY=0      # 允许跨机
export ROS_STATIC_PEERS=192.168.1.10   # 只在组播不通时加
```

```powershell
$env:ROS_DOMAIN_ID="42"; $env:ROS_LOCALHOST_ONLY="0"
$env:ROS_STATIC_PEERS="192.168.1.10"
```

字段说明：域号避开同事正在用的号并写进部署文档；`ROS_STATIC_PEERS` 写**对方** IP，不写自己；改 `~/.bashrc` 前先在同一终端验证，避免污染全局环境。

### 6.4 真实系统落地

移动机器人整机通常是：底盘 MCU 节点 + 激光雷达驱动 + 定位 + Nav2，分布在 2–3 台计算单元上，靠同一域号组成一个逻辑系统。工程约定：域号作为**系统参数**写进启动脚本与部署文档；同现场多台机器人用不同域号隔离（否则会收到别人的速度指令）；部署前准备 `ROS_STATIC_PEERS` 兜底预案。

## 7. 实验（无硬件可复现）

**【仿真验证】域隔离实验**

- 目标：证明域号不同 = 完全隔离。环境：一台电脑，两个终端。
- 步骤：终端 1 `export ROS_DOMAIN_ID=7; ros2 run demo_nodes_cpp talker`；终端 2 `export ROS_DOMAIN_ID=8; ros2 topic list`。
- 预期：终端 2 **看不到 `/chatter`**（可能只有 `/parameter_events`、`/rosout`）。
- 判据：终端 2 改成域 7 后立刻能看到 `/chatter`，`ros2 topic echo /chatter` 有数据。
- 停止：两端 `Ctrl+C`。

**【仿真验证】组播阻断实验**

- 步骤：容器/虚拟机设“仅主机”网络，或防火墙丢弃 7400 段 UDP 组播，观察 `ros2 node list` 为空。
- 判据：加 `ROS_STATIC_PEERS` 后恢复。这条实验对应客户现场大部分“多机连不上”。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 定义 | 正常区间 | 异常含义 |
|---|---|---|---|
| 发现延迟 | 启动到出现在 `node list` | 亚秒到数秒 | 数十秒 = 组播限速或节点过多 |
| 端点匹配率 | 实际订阅数/期望订阅数 | 100% | 不足 = QoS 不兼容或发现未完成 |
| 发现带宽占比 | 发现流量/总带宽 | <5% | 过高 = Participant 过多 |
| 端到端延迟 | 打时间戳测量 | 依应用 | 抖动大 = 队列积压或 CPU 抢占 |

### 8.2 故障树

```mermaid
flowchart TD
  S["现象: topic list 看不到对方话题"] --> A{"两台 ROS_DOMAIN_ID 相同?"}
  A -->|否| A1["域隔离: 各自只看到本地, 统一域号"]
  A -->|是| B{"同机还是跨机?"}
  B -->|同机| B1{"ROS_LOCALHOST_ONLY 一致?"}
  B1 -->|否| B2["locator 只发回环, 统一为 0"]
  B1 -->|是| C["守护进程缓存 / RMW 实现不同"]
  B -->|跨机| D{"能 ping 通?"}
  D -->|否| D1["网络/路由/防火墙"]
  D -->|是| E{"组播可达?"}
  E -->|否| E1["交换机/防火墙阻断, 用 STATIC_PEERS"]
  E -->|是| F["主机名解析或 RMW 不一致"]
```

### 8.3 三个真实故障模式

**故障 1：两个终端域号不同。** 现象：无任何报错，**列表里就是没有**。证据：两端 `echo $ROS_DOMAIN_ID`。处理：统一域号并写进启动脚本。

**故障 2：节点和话题都能看到，但 `ros2 topic echo` 卡住、`ros2 topic hz` 无输出。** 这是“发现成功、匹配失败”。证据：`ros2 topic info -v` 显示两个端点 Reliability 不一致（一个 BEST_EFFORT、一个 RELIABLE）。处理：统一 QoS（见 [[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]）。

**故障 3：容器/虚拟机内一切正常，宿主机看不到。** 根因：容器网络隔离，DDS 公布的是容器内部地址。证据：容器内 `ip addr` 与宿主机不同网段。处理：Linux 用 `--network=host`，或统一 `ROS_STATIC_PEERS`，或同机改用共享内存传输。

**排查顺序**：① 比对 `ROS_DOMAIN_ID`；② `ros2 daemon stop` 后 `ros2 node list`；③ `ping` 对端 + `topic info -v`；④ 加 `ROS_STATIC_PEERS` 重试；⑤ 隔离网络下关防火墙做对照；⑥ 最后才怀疑代码。

## 9. 常见误区

1. **“有话题就说明通信正常。”** 错。列表只反映元数据发现，须用 `echo`/`hz` 验证数据。
2. **“无中心所以零配置。”** 错。域号、发现范围、中间件实现必须一致。
3. **“域号随便填大数更安全。”** 错。域号影响端口计算，超出推荐区间会与系统端口冲突。
4. **“多机连不上就关防火墙。”** 不安全。优先 `ROS_STATIC_PEERS` 或放行规则。
5. **“一个功能一个进程最好。”** 错。发现开销 $O(N^2)$，大系统应上组合节点。

## 10. 自测与面试

**概念题**：发现的两个阶段各交换什么？答：SPDP 组播公告 participant 与 locator；SEDP 点对点交换端点与 QoS。前者失败=互相看不见，后者失败=看得见节点看不见话题。

**原理题**：去掉 Master 为何更适合多机？答：Master 是单点故障与单点瓶颈；无中心发现让任意两点直连，一台掉线不影响其他连接。代价是发现流量平方增长与配置一致性要求更高。

**工程题**：3 台机器人共用一台交换机且要互不干扰，怎么做？答：各分配不同域号并写入启动脚本；统一 `RMW_IMPLEMENTATION`；交换机不支持组播时各配自己的 `ROS_STATIC_PEERS`；配置纳入版本管理。

**排障题**：`node list` 只有本机节点，如何定位？答：按“域号 → 回环设置 → 网络可达 → 组播可达 → 中间件一致 → 守护进程缓存”逐层验证，每步留命令输出作证据。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/00-ROS2系统教程]]、[[03-编程与开发基础/01-Linux/Linux网络与系统诊断]]
- 下游：[[07-ROS与机器人仿真/01-ROS2基础/节点生命周期与执行器]]、[[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]
- 协作：[[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]、[[07-ROS与机器人仿真/02-ROS2进阶/ROS2组件与进程内通信]]
- 测试：[[10-机器人测试与验证/00-机器人测试体系]]、[[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]

## 12. 参考资料

- ROS 2 官方文档（概念、教程、发行版选择）：https://docs.ros.org/ ，访问日期 2026-12-03
- ROS 2 设计文档（架构与中间件抽象）：https://design.ros2.org/ ，访问日期 2026-12-03
- OMG DDS / RTPS 规范（SPDP、SEDP 权威定义）：https://www.omg.org/spec/DDS/ ，访问日期 2026-12-03
- 说明：默认中间件与发现范围变量的可用性随发行版变化，**以官方文档为准**。
