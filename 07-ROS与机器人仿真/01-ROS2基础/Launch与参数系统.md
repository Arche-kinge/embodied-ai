---
type: system
domain: 07-ROS与机器人仿真
level: beginner
status: active
updated: 2026-12-03
---
# Launch 与参数系统（Launch Files and Parameters）

> 一个机器人系统要起 12 个节点、3 个命名空间、一份 YAML 参数。靠开 12 个终端手敲命令，第 3 次调试就会开始出错。launch 把“启动一个系统”变成“执行一份可版本管理的描述”。

## 1. 为什么需要它

手动启动的失败模式是固定的：忘了 source 环境、节点顺序错、参数写在代码里改了要重编译、同一个包起两次端口冲突、某个节点用了错误的命名空间却看起来一切正常。更糟的是**这些错误不能复现**——每个人终端里的顺序不同。

launch 做四件事：① 按声明启动多个进程；② 把参数、命名空间、重映射集中管理；③ 用条件与事件表达“先起 A 再起 B”；④ 让启动过程本身可版本管理、可被测。

参数系统（Parameters）解决另一个问题：**同一个节点在不同场景下要不同配置**（仿真 vs 真机、实验室 vs 现场）。硬编码在源码里，改一次要重编译；做成参数，改一行 YAML 即可。

与“写一个 bash 脚本起节点”的区别：bash 无法表达节点间依赖、无法把参数注入运行中的节点、无法查询/修改运行中节点的参数，也没有统一的退出与日志管理。launch 是**结构化的启动编排**，不是命令堆叠。

## 2. 前置知识与边界

**前置（依赖）**：节点与执行器见 [[07-ROS与机器人仿真/01-ROS2基础/节点生命周期与执行器]]；服务与动作见 [[07-ROS与机器人仿真/01-ROS2基础/服务与动作通信]]；包与工作空间见 [[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]。

**范围**：`launch.py` 结构、参数声明与覆盖、YAML 参数文件、命名空间与重映射、条件包含、参数回调、生产级启动编排。

**不适用**：XML/YAML 格式的 launch 写法（以官方文档为准）；ros2_control 控制器参数细节见 [[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]。

**发行版说明**：`launch` 的 API（如 `Node` 的 `parameters=`、`condition=`）与 `ros2 param` 子命令在各发行版有差异，**一律以官方文档为准**。

## 3. 直观理解

把 launch 想成**剧组通告单**：几点开拍（时序）、谁上场（节点）、穿什么戏服（参数）、在哪个棚（命名空间）、谁先谁后（依赖）、临时改台词（重映射）。

参数则是**设备上的旋钮**：旋钮有名字、类型、默认值、允许范围。拧旋钮（`ros2 param set`）不需要拆机器（重编译），但**有些旋钮只能在开机前设定**（例如 `use_sim_time`），开机后再拧无效——这是参数系统最常见的坑。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $N$ | 一次 launch 启动的节点数 | 个 |
| $t_i$ | 第 $i$ 个节点的启动耗时 | s |
| $t_{\text{ready}}$ | 首个可用节点出现的时间 | s |
| $T_{\text{total}}$ | 系统全部就绪时间 | s |
| $p_k$ | 第 $k$ 个启动步骤失败概率 | 无量纲 |
| $P_{\text{ok}}$ | 一次启动全部成功的概率 | 无量纲 |

### 4.2 启动时间与可靠性

并行启动（默认）时：

$$
T_{\text{total}}\approx \max_i t_i + t_{\text{overhead}}
$$

串行依赖（用事件或 `TimerAction` 串联）时：

$$
T_{\text{total}}\approx \sum_{i=1}^{N} t_i
$$

启动成功概率（各步骤独立假设）：

$$
P_{\text{ok}}=\prod_{k=1}^{N}\left(1-p_k\right)
$$

- $N=12$、$p_k=0.01$ → $P_{\text{ok}}\approx0.886$，即**约每 9 次就有一次启动失败**。
- 结论：减少启动步骤、把可失败步骤做成可重试，比“多试几次”更有效。这也是**生命周期节点 + 健康检查**的动机（见 [[07-ROS与机器人仿真/07-机器人系统集成/机器人系统集成与启动编排]]）。

### 4.3 参数的类型与作用域

参数是“名字 → 值（带类型）”的映射，每个节点私有：

- **类型**：bool / int / double / string / 数组 / 字节数组。**类型在首次声明时确定**，之后不能改类型。
- **作用域**：`/node_name.param_name`；带命名空间时是 `/ns/node_name.param_name`。
- **生效时机**：启动时（`parameter_overrides`）或运行时（`ros2 param set`，需要节点允许）。

`use_sim_time` 是典型“只能启动时设”的参数：它影响节点内部时钟源的选择，运行时修改对已创建的定时器无效。

## 5. 内部实现与数据流

### 5.1 launch 的执行模型

```mermaid
flowchart TD
  L["launch.py: generate_launch_description()"] --> D["LaunchDescription"]
  D --> A1["DeclareLaunchArgument"]
  D --> A2["Node 动作"]
  D --> A3["IncludeLaunchDescription"]
  D --> A4["GroupAction(PushRosNamespace)"]
  D --> A5["TimerAction / EventHandler"]
  A2 --> E["launch 服务: 创建进程, 注入参数/重映射"]
  E --> F["节点进程启动"]
  F --> G["发布 /rosout, 声明参数"]
  G --> H["register_event_handler 回报状态"]
```

要点：`generate_launch_description()` 返回一个 `LaunchDescription`，里面是**动作（Action）**列表；launch 服务按顺序执行动作，异步等待进程就绪。参数不是“命令行参数”，而是通过 launch 服务注入节点启动配置的键值对。

### 5.2 参数解析优先级

```mermaid
sequenceDiagram
  participant U as 用户: ros2 launch pkg x.launch.py arg:=v
  participant L as launch 服务
  participant N as 节点进程
  U->>L: 启动请求 + 参数覆盖
  L->>L: 展开 LaunchConfiguration(arg)
  L->>N: 进程启动 + parameter_overrides(YAML/字典)
  N->>N: declare_parameter(默认值)
  Note over N: 覆盖值优先于代码默认值
  N-->>L: 参数声明完成
  L-->>U: 启动结果
```

优先级从高到低：**命令行/launch 覆盖 > YAML 文件 > 代码里的 `declare_parameter` 默认值**。搞清楚这个顺序，能解决 90% 的“我改了 YAML 但没生效”。

### 5.3 关键配置字段

| 字段 | 作用 | 典型值 | 影响 |
|---|---|---|---|
| `package` / `executable` | 定位要启动的程序 | 包名/可执行名 | 拼错 → 启动即失败 |
| `name` | 节点名（可覆盖） | 唯一名 | 重名 → 参数串台 |
| `namespace` | 命名空间 | `/robot1` | 决定话题前缀与参数路径 |
| `parameters` | 参数字典或 YAML 路径 | `[{...}]` / `['cfg.yaml']` | 覆盖代码默认值 |
| `remappings` | 话题/服务重映射 | `[('/scan','/lidar')]` | 接口适配 |
| `condition` | 条件启动 | `IfCondition(...)` | 灰度/分支启动 |
| `output` | 日志输出位置 | `'screen'` | 影响排障可见性 |
| `respawn` | 崩溃自动重启 | `True` | 提高可用性，但会掩盖 bug |

## 6. 工程实现

### 6.1 生产级 launch 文件骨架

```python
# bringup.launch.py
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, TimerAction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim = LaunchConfiguration('use_sim')
    ns = LaunchConfiguration('ns')
    cfg = PathJoinSubstitution(
        [FindPackageShare('my_bringup'), 'config', 'params.yaml'])

    driver = Node(
        package='my_driver', executable='driver_node',
        name='driver', namespace=ns,
        parameters=[cfg, {'use_sim_time': use_sim}],
        output='screen',
        respawn=True, respawn_delay=2.0,
    )
    controller = Node(
        package='my_control', executable='ctrl_node',
        name='controller', namespace=ns,
        parameters=[cfg],
        remappings=[('/cmd_vel', '/base/cmd_vel')],
        output='screen',
    )
    start_controller_after_driver = RegisterEventHandler(
        OnProcessExit(target_action=driver,
                      on_exit=[TimerAction(period=2.0, actions=[controller])])
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='启用仿真时间'),
        DeclareLaunchArgument('ns', default_value='robot1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        GroupAction([PushRosNamespace(ns), driver]),
        start_controller_after_driver,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('my_viz'), 'launch', 'rviz.launch.py'])),
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
```

逐段解释：

- `DeclareLaunchArgument`：定义可用参数及默认值，等于给 launch 文件一个**显式接口**；未声明的 `x:=...` 会被忽略或报错（行为以发行版为准）。
- `LaunchConfiguration('use_sim')`：在**执行期**取值的占位符，不能在 Python 里直接当字符串用。
- `PathJoinSubstitution([FindPackageShare(...), ...])`：跨平台拼路径，避免硬编码绝对路径。
- `parameters=[cfg, {...}]`：列表**后者覆盖前者**，所以“YAML 打底 + 局部覆盖”是推荐写法。
- `respawn=True`：崩溃自动重启；注意这会掩盖真实 bug，只在生产/演示用。
- `RegisterEventHandler(OnProcessExit(...))`：用**事件**表达依赖，比 `sleep` 可靠；但注意 `OnProcessExit` 在正常退出时也触发。
- `GroupAction([PushRosNamespace(ns), driver])`：给一组动作统一加命名空间，便于多机器人部署。

### 6.2 参数 YAML

```yaml
# config/params.yaml
/driver:
  ros__parameters:
    port: "/dev/ttyUSB0"
    baudrate: 115200
    frame_id: "laser_link"
    use_sim_time: false
/controller:
  ros__parameters:
    kp: 1.2
    ki: 0.05
    max_vel: 0.8
    wheel_radius: 0.075
```

- 顶层键是**节点全名**（含命名空间），必须与 `Node(name=..., namespace=...)` 拼出的名字一致，否则参数**静默不生效**。
- `ros__parameters` 是固定关键字，少写或拼错会导致整段被忽略。
- 数值类型由 YAML 推断：`1` 是 int、`1.0` 是 double，与节点声明的类型不匹配会报错。

### 6.3 节点侧：声明、读取、回调

```python
# param_node.py
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult


class ParamNode(Node):
    def __init__(self):
        super().__init__('param_node')
        self.declare_parameter('max_vel', 0.5)       # 声明 + 默认值
        self.declare_parameter('frame_id', 'base_link')
        self.max_vel = self.get_parameter('max_vel').value
        self.add_on_set_parameters_callback(self.on_set)

    def on_set(self, params):
        for p in params:
            if p.name == 'max_vel' and not (0.0 < p.value <= 2.0):
                return SetParametersResult(
                    successful=False, reason='max_vel 必须在 (0, 2] 内')
            if p.name == 'max_vel':
                self.max_vel = p.value              # 立即生效
        return SetParametersResult(successful=True)


def main():
    rclpy.init(); node = ParamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
```

关键行：`declare_parameter` 必须先于 `get_parameter`，否则抛 `ParameterNotDeclaredException`；`add_on_set_parameters_callback` 是**校验入口**，返回 `successful=False` 时 `ros2 param set` 会失败并给出 reason；回调里不要做阻塞操作。

### 6.4 运行与参数操作

```bash
ros2 launch my_bringup bringup.launch.py use_sim:=true ns:=robot1
ros2 param list /robot1/driver
ros2 param get /robot1/driver port
ros2 param set /robot1/controller max_vel 1.0
ros2 param dump /robot1/controller
ros2 param load /robot1/controller params.yaml
```

预期输出：

```
# ros2 param get
String value is: /dev/ttyUSB0
# ros2 param set（被回调拒绝时）
Setting parameter failed: max_vel 必须在 (0, 2] 内
```

### 6.5 真实系统落地

- **仿真/真机切换**：同一 launch 用 `use_sim:=true/false` 切换时钟与硬件插件，参数文件分成 `sim.yaml` 与 `real.yaml` 两套。
- **多机器人**：每个机器人一个命名空间 + 一份参数，`PushRosNamespace` 统一加前缀，避免话题串台。
- **相机/雷达标定值**：外参放 YAML，启动时注入，禁止硬编码在源码里（否则每台机器要重编译）。

## 7. 实验（无硬件可复现）

**【仿真验证】参数优先级实验**

- 目标：验证“命令行 > YAML > 代码默认值”。
- 步骤：① 代码默认 `max_vel=0.5`，YAML 写 `0.8`，启动后 `ros2 param get` 应为 0.8；② 追加 `-p max_vel:=1.2` 或 launch 覆盖，应变为 1.2；③ `ros2 param set` 设 3.0，应被回调拒绝。
- 判据：三次读值分别对应三个优先级；拒绝时能看到 reason。
- 停止：`Ctrl+C`（launch 会带走子进程）。

**【仿真验证】条件启动实验**：`rviz:=false` 启动，`ros2 node list` 中不应出现 `rviz2`；改 `true` 后出现。判据：节点列表与条件一致。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| 启动成功率 | 成功启动次数/总次数 | >95% | 端口冲突、路径错、依赖缺失 |
| 就绪时间 | 到全部节点 active | 依系统 | 过长 = 串行 sleep 或设备等待 |
| 参数生效率 | 期望值=实际值 的项数比 | 100% | YAML 节点名或类型不匹配 |
| 启动节点数 | `node list` 计数 | 与设计一致 | 少了 = 条件写错或进程崩溃 |

### 8.2 三个真实故障模式

**故障 1：`package 'xxx' not found`。** 报错原文（形态）：`Caught exception in launch ... Package 'xxx' not found`。根因：没 source 工作空间、包名拼错、包未安装。证据：`ros2 pkg list | grep xxx`。处理：source `install/setup.bash`；确认 `package.xml` 的包名。

**故障 2：YAML 参数不生效。** 现象：`ros2 param get` 仍是代码默认值，**没有任何报错**。根因：顶层节点名与 `name`+`namespace` 拼出的名字不一致，或漏写 `ros__parameters`，或类型不匹配（YAML 是 int、代码声明 double）。证据：`ros2 param dump <节点>` 与实际 YAML 对比。处理：用 `ros2 node list` 查全名，逐字符核对。

**故障 3：节点时有时无，日志里 `process has died`。** 报错原文形态：`[ERROR] ... process has died [pid xxx, exit code 1]`。根因：端口/设备冲突、依赖节点未就绪、`respawn` 反复重启。证据：加 `output='screen'` 看子进程日志；`ros2 run` 单独跑一次。处理：用事件/生命周期替代 `sleep`，加健康检查，避免盲目 `respawn`。

**排查顺序**：① `ros2 launch ... --show-args` 看参数接口；② `ros2 node list` 看实际节点与命名空间；③ `ros2 param dump` 对比 YAML；④ 单独 `ros2 run` 复现；⑤ 看 launch 与子进程日志。

## 9. 常见误区

1. **“`sleep 5` 能解决启动顺序。”** 不可靠。机器负载不同，5 秒可能不够也可能浪费；用事件或生命周期状态。
2. **“参数改了立刻生效。”** 不一定。只有实现了参数回调的节点才支持动态生效；`use_sim_time` 等只能启动时设。
3. **“YAML 里写相对路径就行。”** 危险。工作目录取决于启动位置，应使用 `FindPackageShare` + `PathJoinSubstitution` 或绝对路径。
4. **“launch 只是把命令写在一起。”** 错。它提供参数注入、条件、事件、命名空间与统一退出管理。
5. **“`respawn=True` 让系统更稳。”** 会掩盖崩溃根因，还可能造成“重启风暴”。生产环境应配合健康检查与告警。

## 10. 自测与面试

**概念题**：参数优先级顺序是什么？答：命令行/launch 覆盖 > YAML 文件 > 代码 `declare_parameter` 默认值；YAML 内部则以后出现的为准。

**原理题**：为什么 `use_sim_time` 通常要在启动时设置？答：它决定节点取时来源（系统时钟 vs `/clock`），影响定时器与 TF 时间基准；运行中修改对已创建的时钟/定时器不生效。

**工程题**：如何用一份 launch 同时支持仿真与真机？答：用 `use_sim` 参数切换时钟、硬件插件与参数文件；两组参数分别放 `sim.yaml`/`real.yaml`；用条件动作控制 RViz、仿真器是否启动。

**排障题**：launch 起来了但参数没生效，怎么查？答：`ros2 node list` 拿节点全名 → 核对 YAML 顶层键 → 检查 `ros__parameters` → `ros2 param dump` 看实际值 → 检查类型是否匹配 → 确认节点是否真的从该 YAML 加载。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/01-ROS2基础/节点生命周期与执行器]]、[[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]
- 下游：[[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]、[[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]
- 协作：[[07-ROS与机器人仿真/07-机器人系统集成/机器人系统集成与启动编排]]、[[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]
- 测试：[[10-机器人测试与验证/08-自动化测试/pytest与ROS2自动化测试]]（launch_testing）
- 应用：[[12-综合项目与工程案例/01-学习型实验项目/ROS2差速机器人仿真项目]]

## 12. 参考资料

- ROS 2 官方文档：Launch 教程与 `launch_ros` API：https://docs.ros.org/en/rolling/Tutorials/ ，访问日期 2026-12-03
- ROS 2 官方文档：Parameters 概念、`ros2 param` 用法与参数回调：https://docs.ros.org/en/rolling/ ，访问日期 2026-12-03
- `launch_ros` API 参考：https://docs.ros.org/en/rolling/p/launch_ros/ ，访问日期 2026-12-03
- 说明：launch API 与 `ros2 param` 子命令随发行版变化，**以官方文档为准**。
