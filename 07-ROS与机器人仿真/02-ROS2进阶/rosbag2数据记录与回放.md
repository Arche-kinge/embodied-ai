---
type: system
domain: 07-ROS与机器人仿真
level: intermediate
status: active
updated: 2026-12-03
---
# rosbag2 数据记录与回放（rosbag2 Recording and Playback）

> 解决一个问题：现场只发生一次的故障、只在满载时出现的抖动、只在某段路才复现的定位漂移——怎么把“那一刻”原封不动搬到办公室，反复重放、反复分析？

## 1. 为什么需要它

调试靠“再跑一次”有三个死结：① 现场不可复现（地面反光、人流、电量、温度都在变）；② 真实故障代价高（撞一次、摔一次就结束）；③ 团队协作需要证据（“我这里没问题”）。

rosbag2 把**话题上的消息按时间顺序落盘**，形成可回放的数据集。它解决四类问题：

- **复现**：把 `/scan`、`/odom`、`/tf`、`/imu`、`/cmd_vel` 一起录下来，回放时算法看到与现场**逐字节相同**的输入。
- **回归测试**：同一段 bag 跑旧版和新版算法，比较输出轨迹，比“感觉更稳了”可信。
- **离线分析**：不用连机器人，直接读 bag 算频率、延迟、丢帧。
- **证据留存**：事故复盘时能给出“当时速度指令是多少、TF 断没断”。

**与“日志（text log）”的区别**：日志记录的是**程序说了什么**（一行文字），bag 记录的是**程序看到了什么**（结构化消息，带类型与时间戳）。日志能告诉你“收到了点云”，bag 能让你重新把那份点云喂给算法。二者互补，不能互相替代；日志分析见 [[10-机器人测试与验证/07-日志与故障排查/ROS2日志与rosbag分析]]。

## 2. 前置知识与边界

**前置（依赖）**：话题、消息类型、QoS 语义见 [[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]] 与 [[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]；时间戳与时钟来源见 [[04-硬件与传感器/01-传感器基础/采样量化与时间同步]]；TF 的时间语义见 [[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]；存储与权限见 [[03-编程与开发基础/01-Linux/Linux文件系统与权限]]。

**本篇范围**：bag 目录结构、存储插件、记录策略与选择、回放与 `/clock`、裁剪转换、体积估算、用 bag 做回归、常见故障。

**不适用**：数据库内部格式（sqlite/mcap 文件布局）、大规模数据湖与标注流水线（待建设：机器人数据集构建）。**发行版说明**：`ros2 bag` 子命令（如 `convert`、`reindex`）、默认存储插件随发行版变化，**以官方文档为准**。

## 3. 直观理解

把 bag 想成**录像机 + 时间轴**：录的时候每帧画面（消息）被打上“拍到的时刻”；放的时候按这条时间轴顺序吐出，并且可以选择倍速、跳到某一秒、只放某几路信号。

一个 bag 目录（rosbag2 的典型产出）长这样：`my_bag/metadata.yaml`（元信息：时长、消息数、话题列表、存储插件）+ `my_bag/my_bag_0.db3`（实际数据；用 sqlite3 插件时是 `.db3`，用 mcap 时为 `.mcap`）。

`metadata.yaml` 是**索引**：`ros2 bag info` 和 `ros2 bag play` 先读它，再决定去哪个文件取数据。这解释了一类经典故障——**数据文件在、metadata 坏了或丢了，bag 就“打不开”**，需要 `ros2 bag reindex` 重建。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $r_i$ | 第 $i$ 个话题的发布频率 | Hz |
| $s_i$ | 该话题单条消息的平均序列化大小 | Byte |
| $T$ | 录制时长 | s |
| $B$ | 总数据量 | Byte |
| $\eta$ | 存储插件的压缩比（未压缩为 1） | 无量纲 |
| $f_s$ | 回放倍速（`--rate`） | 无量纲 |

### 4.2 体积估算

$$
B \approx \frac{1}{\eta}\sum_{i=1}^{n} r_i\, s_i\, T
$$

- 求和遍历被录的 $n$ 个话题；$r_i s_i$ 是第 $i$ 路的字节速率，乘时长得总量。
- 例：`/scan` 10 Hz × 8 KB = 80 KB/s；`/camera/image` 30 Hz × 300 KB = 9 MB/s；`/tf` 50 Hz × 200 B = 10 KB/s。录 10 分钟（600 s）：点云 48 MB、图像 5.4 GB、TF 6 MB。**结论：图像是体积主要来源**，调试定位问题时通常不需要录原始图像。
- 反过来用：磁盘可用 20 GB、预留 30% 余量，则可用于录制的约 14 GB；若总速率 9.1 MB/s，可录约 $14\times10^9/9.1\times10^6\approx 1538$ s ≈ 25 min。

### 4.3 时间语义：录制时间 vs 消息时间

每条记录带两个时间：**接收时间**（bag 写入时刻）与**消息头时间戳**（传感器采集时刻）。回放时 rosbag2 默认按**接收时间**排序输出，而算法通常用消息头时间戳做融合。

后果：如果驱动有 100 ms 缓冲，采集时刻与接收时刻差 100 ms，回放时这个差被“忠实保留”。这既是优点（真实复现延迟）也是陷阱（你以为录到的是“同一时刻”的多传感器数据）。**做多传感器同步评估时，必须用消息头时间戳，不能用 bag 的接收时间。**

### 4.4 回放时钟

回放有两种时钟模式：

- **不发布 `/clock`（默认）**：节点用系统墙钟。bag 会尽快把消息吐出来，节奏由 `--rate` 控制，但节点里的 `now()` 是真实时间。适合“喂数据”类离线处理。
- **发布 `/clock`（`--clock`）**：rosbag2 成为时间源，所有设置 `use_sim_time:=true` 的节点用 bag 时间。此时 TF、定时器、超时判断都与录制时一致。**仿真时间回放必须用这一模式**，否则 TF 会报外推、定时器按真实时间跑、算法行为完全变形。

判据：回放时 `ros2 param get /你的节点 use_sim_time` 必须是 `True`，且 `ros2 topic echo /clock` 有输出。

## 5. 内部实现与数据流

```mermaid
flowchart LR
  A["订阅者<br/>按 QoS 收消息"] --> B["SequentialWriter<br/>按接收时间入队"]
  B --> C["StoragePlugin<br/>sqlite3 / mcap"]
  C --> D["数据文件 .db3/.mcap"]
  B --> E["metadata.yaml"]
  D --> F["SequentialReader"]
  E --> F
  F --> G["按时间戳排序回放"]
  G --> H["/clock 与各话题"]
```

关键机制：

- **写入是“按到达顺序追加”**，不在内存里全局排序；所以录制的实时性取决于磁盘写入速度，而不是 CPU。
- **QoS 决定录到什么**：订阅端 QoS 与被录话题不兼容时，消息根本不到录制器，bag 里就是空的——而且**不报错**。这是“录了但没数据”的第一大原因。
- **回放是“多路归并”**：读取器按时间戳把多个话题合并成一条时间线，因此倍速与跳转都能做到。

| 参数/选项 | 作用 | 典型用法 | 影响 |
|---|---|---|---|
| `-a/--all` | 录所有话题 | 快速抓现场 | 体积不可控，容易录进无关大话题 |
| `-o/--output` | 输出目录名 | `-o fault_001` | 已存在同名目录会拒绝 |
| `--max-bag-size` / `--max-bag-duration` | 分卷阈值 | 按 1 GB 或 60 s 切分 | 便于分段传输与分析 |
| `--compression-mode` | 压缩 | `file` + `zstd` | 省盘、增 CPU；回放透明解压 |
| `--qos-profile-overrides-path` | 覆盖订阅 QoS | YAML 指定 reliability | 解决“录不到”的关键手段 |
| `--storage` | 选存储插件 | `sqlite3`/`mcap` | 影响工具链兼容性与随机访问能力 |
| `--rate`（play） | 倍速 | `0.5` 慢放、`2.0` 快放 | 影响实时性与 CPU 压力 |

## 6. 工程实现

### 6.1 最小录制与查看

```bash
# 只录关心的四路，输出到 ./bags/fault_001
ros2 bag record -o bags/fault_001 /scan /odom /tf /cmd_vel

# 查看元信息：时长、消息数、每话题类型与条数
ros2 bag info bags/fault_001
```

`ros2 bag info` 预期形态（字段随版本略异）：

```
Files:             bags/fault_001_0.db3
Bag size:          48.2 MiB
Storage id:        sqlite3
Duration:          612.4s
Messages:          73420
Topic information: Topic: /scan | Type: sensor_msgs/msg/LaserScan | Count: 6124 | ...
```

逐项用途：`Duration` 判断是否录够；`Messages` 与 `Count` 用于算实际频率（`Count/Duration`）；`Storage id` 决定后面能用哪些工具；`Type` 用来确认接口版本没变。

### 6.2 录不到数据时：覆盖 QoS

若话题发布端是 `BEST_EFFORT`（很多传感器驱动如此），而录制器默认 `RELIABLE`，两者不兼容，bag 为空。用 YAML 覆盖：

```yaml
# qos_override.yaml
/scan:
  reliability: best_effort
  durability: volatile
```

```bash
ros2 bag record -o bags/scan_only --qos-profile-overrides-path qos_override.yaml /scan
```

键是**话题名**（含命名空间，如 `/robot1/scan`），不是消息类型。改完用 `ros2 bag info` 看 `Count` 是否非零来验证。

### 6.3 回放

```bash
# 仿真时间回放：先让节点用 sim time，再回放
ros2 bag play bags/fault_001 --clock --rate 1.0 --start-offset 30
```

- `--clock`：发布 `/clock`，配合各节点 `use_sim_time:=true`。
- `--start-offset 30`：从第 30 s 开始，跳过启动阶段的无用数据。
- `--rate 0.5`：慢放，便于观察；但注意**算法内部若假设 10 Hz 定时器，慢放会让它“以为”时间变慢**，行为与现场不同。做回归测试时 `--rate` 必须为 1.0。
- `-l/--loop`：循环回放，适合压测；会不断重置 `/clock`，某些节点会因时间跳变报错。

### 6.4 裁剪与转换

```bash
# 1) 裁剪：用 convert 的 YAML 描述输入输出（convert.yaml）
#    output_bag: {storage_id: sqlite3, uri: bags/fault_001_trim}
#    input_bags: [{uri: bags/fault_001, storage_id: sqlite3, topics: [/scan, /tf, /odom]}]
ros2 bag convert -i bags/fault_001 -o convert.yaml
# 2) 元数据损坏时重建索引
ros2 bag reindex bags/fault_001
```

`convert` 的 YAML 是“输入-输出”描述：`topics` 决定裁剪；还可用时间区间与消息过滤进一步缩小。`reindex` 只重扫数据文件重建 `metadata.yaml`，不改数据——这是“文件在但打不开”的首选修复。

### 6.5 用 Python 直接读 bag（做回归脚本）

```python
import sqlite3
from pathlib import Path

# 直接读 sqlite3 插件产物，不依赖 ROS 环境，适合 CI 做快速统计
db = sorted(Path('bags/fault_001').glob('*.db3'))[0]
con = sqlite3.connect(str(db))
rows = con.execute("SELECT topic_id, COUNT(*), MIN(timestamp), MAX(timestamp) "
                   "FROM messages GROUP BY topic_id").fetchall()
for topic_id, count, t_min, t_max in rows:
    dur = (t_max - t_min) / 1e9
    print(f'topic_id={topic_id} count={count} rate={count/dur:.2f} Hz')
con.close()
```

- `messages` 表是 sqlite3 插件的实际表名（数据在 `data` 列，时间戳单位 ns）；不同插件/版本字段可能不同，**以官方文档与 `sqlite3 .schema` 为准**。
- 用途：CI 里不启动 ROS 也能断言“bag 里 `/scan` 频率是否在 9–11 Hz”，比 `ros2 bag info` 更适合做门禁。
- 若用 mcap 插件，应改用 mcap 官方 Python 库读取，别硬套 sqlite。

## 7. 实验（无硬件可复现）

**【仿真验证】录一段、回放一段、证明可复现**

```bash
# 终端 1：产生数据（turtlesim 会发布 /turtle1/cmd_vel 与 /turtle1/pose）
ros2 run turtlesim turtlesim_node
# 终端 2：录制
ros2 bag record -o bags/turtle_demo /turtle1/pose /turtle1/cmd_vel
# 终端 3：让乌龟动一会儿
ros2 run turtlesim turtle_teleop_key
# 录 30 s 后 Ctrl+C，检查
ros2 bag info bags/turtle_demo
```

然后关闭 turtlesim，只回放：

```bash
ros2 bag play bags/turtle_demo --clock
ros2 topic echo /turtle1/pose --once
```

判据：`info` 的 `Duration` ≈ 30 s、两个话题 `Count` 均非零；回放时 `echo` 能收到与录制时同量级的位置值，且 `ros2 topic hz /turtle1/pose` 约等于原始频率。终止：`Ctrl+C`，`ros2 bag play` 播完会自动退出。

**【离线数据】故意制造“录不到”**：用 `ROS_DOMAIN_ID` 不同的终端发布 `BEST_EFFORT` 话题并录制，观察 `Count: 0`，再用 6.2 的 YAML 覆盖 QoS 重录，`Count` 变为非零。这个对照是“bag 为空”故障的标准验证手法。

## 8. 测试与故障排查

| 指标 | 定义 | 正常区间 | 异常含义 |
|---|---|---|---|
| 话题覆盖率 | 实录话题数/应录话题数 | 100% | 不足 = QoS 不兼容或漏写话题名 |
| 实收频率 | `Count/Duration` | 设计值 ±10% | 偏低 = 丢帧、CPU 饱和、磁盘慢 |
| 时间断裂数 | 相邻消息时间戳跳变 > 1 s 的次数 | 0 | >0 = 节点重启或时钟跳变 |
| 体积速率 | bag 大小/时长 | 预算内 | 超预算 = 录了图像等大话题 |
| 回放时钟一致性 | 节点 `use_sim_time` 与 `/clock` | 全部一致 | 不一致 = TF 外推、定时器错乱 |

### 8.1 故障树

```mermaid
flowchart TD
  S["bag 有问题"] --> A{"哪一步"}
  A -->|"record 后 info 为空"| A1["QoS 不兼容 / 话题名含命名空间写错"]
  A -->|"info 打不开"| A2["metadata 损坏 → reindex；或路径错"]
  A -->|"play 卡住"| A3["被回放话题有订阅者但 QoS 不匹配 / 磁盘慢"]
  A -->|"play 后算法异常"| A4["use_sim_time 未开 / 未加 --clock"]
  A -->|"录到一半中断"| A5["磁盘满 / 进程被杀 → 数据不完整"]
```

### 8.2 报错原文与处理（措辞随版本略异）

**① 目录已存在**

```
[ERROR] [rosbag2_storage]: Could not create bag: bag directory 'bags/fault_001' already exists
```

原因：`-o` 指定的目录已存在（rosbag2 不覆盖）。处理：换名或先确认旧数据是否需要保留，**不要直接 `rm -rf`**（可能是唯一证据）；需要追加录制时用 `ros2 bag record -a -o 新目录` 再合并。

**② 打不开 bag**

```
[ERROR] [rosbag2_storage]: Failed to open bag 'bags/fault_001': unable to open database file
```

常见原因：路径写错、权限不足（见 [[03-编程与开发基础/01-Linux/Linux文件系统与权限]]）、bag 还在被另一个进程录制（sqlite 锁）。处理：`ls -l` 确认文件与权限；确认没有第二个 `record` 在写同一目录；跨机器拷贝时**整个目录一起拷**（只拷 `.db3` 会缺 `metadata.yaml`）。

**③ 元数据缺失/损坏**

```
[ERROR] [rosbag2_storage]: Error opening bag ...: metadata.yaml not found
```

原因：录制过程中进程被 `kill -9`、断电、磁盘满，数据文件写完但元信息没落盘。处理：

```bash
ros2 bag reindex bags/fault_001
```

`reindex` 会重扫数据文件并重建 `metadata.yaml`；若数据文件本身被截断，只能恢复已写入的部分，并明确标注“数据不完整”。

**④ 回放后时间不对、TF 报外推**

```
Lookup would require extrapolation into the future. ...
```

原因：回放加了 `--clock`，但节点没设 `use_sim_time:=true`，节点在墙钟上查 TF，而 TF 时间戳来自 bag 的过去时刻。处理：启动时统一 `--ros-args -p use_sim_time:=true`，或写进 launch；确认 `ros2 topic echo /clock` 有输出。这条故障在“回放复现”场景中出现频率最高。

**⑤ 磁盘写满**：报错形态为 `disk I/O error` 或 `No space left on device`。图像类话题把磁盘写满（见 4.2 估算）。处理：事前 `df -h` 检查余量并设 `--max-bag-size` 分卷，事后清理不需要的大话题数据，把“录制前检查余量”写进现场清单。

## 9. 常见误区

1. **“`-a` 全录最保险。”** 全录往往把相机原始图也录进去，几分钟几十 GB，反而导致录制中断丢数据。应按问题选话题，宁可多录 `/tf`、`/cmd_vel` 这类小体积关键信号。
2. **“回放不需要 `--clock`。”** 不加 `--clock` 时节点用墙钟，bag 数据的时间戳在过去，TF、超时、积分全部错位。复现实验必须仿真时间。
3. **“bag 里消息顺序就是采集顺序。”** 回放按接收时间归并，消息头时间戳才是采集时刻。做同步评估要用头时间戳。
4. **“bag 可以替代日志。”** bag 没有日志级别、没有异常栈、没有“为什么走了这个分支”。排障要 bag + 日志 + 参数快照三件套。
5. **“回放倍速随便调，反正数据一样。”** 倍速改变的是算法感知到的时间流速，带定时器与超时的逻辑行为会变。回归测试固定 `--rate 1.0`。

## 10. 自测与面试

**概念题**：bag 目录里 `metadata.yaml` 和数据文件各起什么作用？答：数据文件存消息本体（sqlite3 的 `.db3` 或 mcap 的 `.mcap`）；`metadata.yaml` 存时长、话题、条数、存储插件等索引信息，工具先读它。缺失时可 `reindex` 重建。

**原理题**：为什么录 `BEST_EFFORT` 的传感器话题会得到空 bag，而且没有报错？答：DDS 的 QoS 兼容性要求订阅端不强于发布端。录制器默认 `RELIABLE` 订阅 `BEST_EFFORT` 发布时不匹配，数据不到录制器；DDS 不做兼容性告警，所以静默为空。用 `--qos-profile-overrides-path` 把订阅改成 `best_effort`。

**工程题**：要在 CI 里用一段 bag 做回归，怎么保证结果可比？答：固定 `--rate 1.0` 与 `--clock`、固定 `use_sim_time`、固定初始位姿（bag 起点即状态）、固定参数文件与软件版本；比较指标（终点位姿、轨迹 ATE、消息处理延迟分位数），并给容差。

**排障题**：现场录的 bag 回放时 RViz 里 TF 树是断的，但 bag 里有 `/tf`，怎么查？答：先 `ros2 bag info` 确认 `/tf` 与 `/tf_static` 都在且 `Count` 非零；再确认回放时 `use_sim_time` 一致；再看 `/tf_static` 是否因 QoS（`TRANSIENT_LOCAL`）没被录到。若只录了动态 `/tf`，静态外参缺失就会断链。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]、[[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]、[[04-硬件与传感器/01-传感器基础/采样量化与时间同步]]
- 下游：[[10-机器人测试与验证/07-日志与故障排查/ROS2日志与rosbag分析]]、[[10-机器人测试与验证/08-自动化测试/CI持续集成与回归]]、[[12-综合项目与工程案例/04-综合模拟案例/机器人故障分析案例集]]
- 协作：[[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]

## 12. 参考资料

- ROS 2 官方文档 · rosbag2 教程与 `ros2 bag` 命令参考：https://docs.ros.org/ ，访问日期 2026-12-03
- rosbag2 仓库（存储插件与 `convert`/`reindex` 说明）：https://github.com/ros2/rosbag2 ，访问日期 2026-12-03
- MCAP 格式规范：https://mcap.dev/ ，访问日期 2026-12-03
- 说明：默认存储插件、`convert` 的 YAML 字段、sqlite 表结构随版本变化，**以官方文档为准**。
