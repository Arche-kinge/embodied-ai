---
type: knowledge
domain: 10-机器人测试与验证
level: intermediate
status: active
updated: 2026-12-03
---
# ROS2 日志与 rosbag 分析

> 一句话：日志回答“系统认为自己发生了什么”，bag 回答“系统实际收发到了什么”。排障时两者必须对齐时间轴。

## 1. 两类证据

| 证据 | 内容 | 强项 | 弱项 |
|---|---|---|---|
| 日志 | 级别、消息、错误码、堆栈 | 语义清晰 | 可能缺失/滞后 |
| rosbag | 话题原始数据、时间戳 | 可回放、可复算 | 体积大、无解释 |
| 指标 | 频率、延迟、CPU | 趋势 | 粒度粗 |
| 截图/视频 | 现场状态 | 直观 | 不可计算 |

**原则**：先用指标发现异常，再用 bag 复现，最后用日志定位代码路径。

## 2. 前置知识

- ROS2 日志系统：[[07-ROS与机器人仿真/00-ROS2系统教程]]
- bag：[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]
- 故障定位：[[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]
- 时间戳：[[04-硬件与传感器/01-传感器基础/采样量化与时间同步]]

## 3. ROS2 日志

### 3.1 级别

| 级别 | 用途 |
|---|---|
| DEBUG | 详细内部状态，默认关闭 |
| INFO | 正常关键事件 |
| WARN | 可恢复异常 |
| ERROR | 功能失败 |
| FATAL | 进程无法继续 |

规律：**WARN 以上必须可行动**，否则会被忽略。

### 3.2 常用命令

```bash
ros2 run rqt_console rqt_console          # 图形化查看/过滤
ros2 launch ... --ros-args --log-level debug
ros2 param set /node use_sim_time true
```

日志文件通常在 `~/.ros/log/`（发行版可能不同，以实际为准）。

### 3.3 结构化日志

不要只打印字符串，要带字段：

```python
self.get_logger().warn(
    f"scan timeout: last={last_age_ms}ms frame={frame_id} seq={seq}"
)
```

好处：可 grep、可统计、可对齐 bag。

## 4. rosbag 记录策略

```bash
# 全量（短时调试）
ros2 bag record -a -o debug_all

# 关键话题（推荐）
ros2 bag record /scan /odom /tf /tf_static /cmd_vel /local_costmap/costmap -o nav_case

# 分片与大小限制
ros2 bag record -a --max-bag-size 500000000 -o long_run
```

策略：

- 常规：关键话题 + 触发式。
- 故障：失败前 30 s + 后 10 s。
- 长测：分片 + 定期清理。

## 5. bag 分析流程

```mermaid
flowchart LR
  B[bag] --> I[ros2 bag info]
  I --> P[按时间切片]
  P --> E[提取话题]
  E --> A[对齐时间轴]
  A --> C[计算指标/画图]
  C --> H[假设与验证]
```

### 5.1 基本信息

```bash
ros2 bag info nav_case
```

看：时长、话题、消息数、频率。

### 5.2 提取与转换

```bash
ros2 bag play nav_case --clock
ros2 topic echo /odom --once
```

或用 Python 读取（sqlite3 存储插件）：

```python
import sqlite3, json

con = sqlite3.connect("nav_case/nav_case_0.db3")
rows = con.execute("select topic_id, timestamp, data from messages limit 5").fetchall()
for topic_id, ts, data in rows:
    print(topic_id, ts, len(data))
```

说明：不同存储插件格式不同；生产分析常用 `rosbag2_py` 或导出 CSV。

## 6. 时间轴对齐

把日志、bag、指标放到同一时间轴：

| 时间 | 事件 | 证据 |
|---|---|---|
| t0 | 开始导航 | 日志 |
| t0+3.2 s | 定位跳变 | /amcl_pose |
| t0+3.5 s | 规划失败 | 日志 ERROR |
| t0+4.0 s | 恢复行为 | BT 日志 |

**关键**：确认所有时间戳来源一致（系统时钟 vs 仿真时钟）。

## 7. 常用分析脚本

```python
import numpy as np

def step_metrics(cmd, actual, dt):
    """计算阶跃响应指标"""
    cmd = np.asarray(cmd); actual = np.asarray(actual)
    overshoot = (actual.max() - cmd[-1]) / max(cmd[-1], 1e-9)
    idx = np.where(np.abs(actual - cmd[-1]) > 0.02 * abs(cmd[-1]))[0]
    settle = idx[-1] * dt if len(idx) else 0.0
    return overshoot, settle

print(step_metrics([1.0]*100, np.linspace(0, 1.2, 100), 0.01))
```

用途：从 bag 提取速度曲线后，量化超调与调节时间。

## 8. 实验（离线）

1. 录制一段“导航失败”的 bag。
2. 用 `ros2 bag info` 确认话题齐全。
3. 回放并观察 `/tf`、`/cmd_vel`、`/local_costmap`。
4. 写脚本统计：定位跳变次数、cmd_vel 震荡频率。
5. 给出根因假设。

判据：能写出“时间-事件-证据”表。

## 9. 测试与故障排查

| 现象 | 证据 | 检查 |
|---|---|---|
| 话题缺失 | bag info | 记录命令/节点 |
| 时间戳回退 | 消息 header | 时钟源 |
| 频率不足 | bag 统计 | QoS/负载 |
| 日志与 bag 不一致 | 时间轴 | use_sim_time |
| 磁盘满 | 系统日志 | 清理/分片 |

## 10. 常见误区

1. **“日志多就够”**：没有字段与时间戳的日志无法分析。
2. **“bag 记全量最好”**：体积与性能会拖垮系统。
3. **“回放不用 clock”**：时间相关逻辑会错。
4. **“只看 ERROR”**：WARN 往往是前兆。
5. **“日志时间可信”**：多机/仿真时钟可能不一致。

## 11. 自测与面试

**概念题**：日志与 bag 的分工？
答：日志给语义与错误码，bag 给原始数据与可回放证据；排障要时间对齐。

**工程题**：如何设计一次故障录包策略？
答：环形缓冲保留最近 30 s，触发后延长 10 s；记录关键话题与 TF；标注触发原因。

**分析题**：bag 里 /scan 正常但 RViz2 不显示，怎么查？
答：QoS、frame_id、Fixed Frame、时间戳。

## 12. 关联

- bag：[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]
- 故障：[[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]
- 时间同步：[[04-硬件与传感器/01-传感器基础/采样量化与时间同步]]
- 自动化：[[10-机器人测试与验证/08-自动化测试/pytest与ROS2自动化测试]]
