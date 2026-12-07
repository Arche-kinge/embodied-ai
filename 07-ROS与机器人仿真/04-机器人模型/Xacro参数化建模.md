---
type: knowledge
domain: 07-ROS与机器人仿真
level: intermediate
status: active
updated: 2026-12-03
---
# Xacro 参数化建模（XML Macros）

> 当你的机器人有 4 种轮距、3 种升降高度、2 种雷达安装方式时，手写 24 份 URDF 是必然出错的。Xacro 让 URDF 变成“带参数和函数的程序”，**一份模板生成所有变体**。

## 1. 为什么需要它

一个移动操作机器人：底盘 2 个驱动轮 + 4 个万向轮 + 升降柱 + 6 轴臂 + 夹爪 + 雷达 + 2 个相机，轻松超过 30 个 link。现实需求还在叠加：

- **同一机型不同配置**：轮距 0.40 m 与 0.45 m 两个版本；升降行程 0.3 m 与 0.6 m。
- **仿真与真机模型差异**：仿真要加 `<gazebo>` 插件与摩擦参数，真机不要。
- **同一段结构重复出现**：4 个万向轮除了安装位置不同，其余 100% 相同。

手写 URDF 时你只有两个选择：复制粘贴（改一处漏三处），或用脚本生成 URDF（自己造一套模板语言，还要维护它）。Xacro 就是**ROS 生态里已经造好的那套模板语言**：它是 URDF 的超集，Python 实现，展开后是合法 URDF。与通用模板引擎（Jinja2/ERB）的区别：那些能生成任意文本但**不理解 URDF 语义**，也无法用 `$(find pkg)` 定位资源；Xacro 专为 URDF 设计，能 include 其他 xacro、能直接用 `$(find)`，并在同一次展开里完成数学求值与条件裁剪。**选择依据**：只做 URDF 参数化就用 Xacro，别为它引入 Jinja。

## 2. 前置知识与边界

**前置（依赖）**：URDF 的 `link`/`joint`/`origin`/`inertial` 语义见 [[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]；`$(find pkg)` 与 `FindPackageShare` 的包路径解析见 [[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]；参数注入整体流程见 [[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]。

**范围**：`property`/`arg`/`macro`/`include`/`if`/`unless` 五类标签、`${}` 数学表达式、参数化底盘与机械臂、展开调试、复用与维护。

**不适用**：Xacro 不能做循环里的递归嵌套过深（展开爆炸）、不能访问网络、不能做运行时决策（运行时参数请用 launch 与节点参数）。SDF 的 `<gazebo>` 高级标签见 [[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]。

**版本说明**：Xacro 的 `--inorder` 选项在新版本中已是默认行为（该选项被废弃），`$(find)` 与 `$(arg)` 的写法跨版本稳定；具体 CLI 选项**以官方文档为准**。

## 3. 直观理解

把 Xacro 想成**带变量的 Excel 表格**：

- `property` = 单元格里定义的常量，后面所有公式都能引用；`macro` = 自定义函数，给它参数（轮半径、安装位置）就吐出一段 XML。
- `include` = 引用另一张工作表；`arg` = 从外部（命令行或 launch）传入的参数，可带默认值；`if/unless` = 条件格式。

关键区别：`property` 是**模板内部**的常量，`arg` 是**模板外部**的接口。对外暴露什么、内部封装什么，就是软件工程里的 API 设计——**改 `arg` 会影响调用方，改 `property` 不会**。手算小例子：你想扫描轮距 $b\in\{0.40,0.45\}$ 看转弯半径 $R=v/\omega$ 的变化。Xacro 里写 `property name="wheel_separation" value="0.45"`，轮子安装的 `y` 写成 `${wheel_separation/2}`，改一个数，两个轮子同时移动，且**永远不会出现左右不对称**。手写 URDF 时把 0.225 写成 0.252 是经典事故。

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $b$ | 轮距（左右轮中心距） | m |
| $r$ | 轮半径 | m |
| $h_i$ | 第 $i$ 段结构的安装高度 | m |
| $n_v$ | 配置变体数 | 个 |
| $n_m$ | 宏的数量 | 个 |
| $L_{\text{tpl}}$ | 模板行数 | 行 |
| $L_{\text{exp}}$ | 展开后 URDF 行数 | 行 |

### 4.2 参数化的收益：从乘法到加法

不做参数化时，维护成本随变体数**线性增长**（每加一个变体，复制一份完整模型）：

$$
L_{\text{manual}} = n_v \cdot L_{\text{exp}}
$$

做了参数化后，只有参数表需要按变体维护，结构只写一次：

$$
L_{\text{xacro}} = L_{\text{tpl}} + n_v \cdot k,\qquad k \ll L_{\text{exp}}
$$

其中 $k$ 是每个变体额外要写的行数（通常就是几行 `arg` 值或一个 YAML）。数值感受：$L_{\text{exp}}=600$ 行、$n_v=6$。手写方案要维护 3600 行，改一个关节限位要改 6 处；Xacro 方案模板约 500 行 + 每个变体 10 行，改限位只改 1 处。**出错概率与“需要同步修改的位置数”成正比**，这就是参数化真正的价值。

### 4.3 展开（expansion）的语义

Xacro 的处理顺序是**一遍深度优先**：

1. 解析所有 `<xacro:arg>`，绑定外部传入值（未传则用默认值）。
2. 顺序求值 `<xacro:property>`，**后定义的会覆盖先定义的**（类似变量赋值，不是常量）。
3. 展开 `<xacro:include>`（相当于文本内联，被包含文件的 property 也会进入同一作用域）。
4. 展开 `<xacro:macro>` 调用，实参替换形参。
5. 求值所有 `${...}` 表达式；`$(find pkg)` 与 `$(arg name)` 也在此阶段替换。
6. 处理 `if`/`unless`，**不满足条件的分支整段删除**（不是注释掉）。由此推出三条工程结论：
- **作用域是全局的**（include 进来的也共享），命名要加前缀避免覆盖，例如 `arm_shoulder_offset` 而不是 `offset`。
- **顺序敏感**：在 `property` 定义之前使用它会报“undefined”，而不是 0。
- **`${}` 里不能有裸字符串**：`${type}` 想得到字符串要写 `'${type}'` 或 `$('${type}')`，否则会被当变量名求值失败。

### 4.4 数值与单位的坑

Xacro 用 Python 求值，所以：

- `${0.30/2}` → `0.15`，正常。
- `${1/2}` → 在 Python 3 下是 `0.5`；但 `${1//2}` 是整除得 `0`——**别用 `//`**。
- `${pi/2}` → `1.5707963267948966`，`pi` 是内置常量，可以直接用；输出保留全精度，要美化可用 `${round(pi/2, 4)}`（可用函数集**以官方文档为准**）。
- **单位永远是 SI**：米、千克、秒、弧度。写 `${wheel_radius_mm/1000}` 比在多层调用里手工换算安全。

## 5. 内部实现与数据流

### 5.1 包结构树

```
src/my_robot_description/
├── package.xml
├── CMakeLists.txt                  # install(DIRECTORY urdf launch rviz config ...)
├── config/
│   ├── robot_v1.yaml               # 变体参数：轮距/升降/传感器开关
│   └── robot_v2.yaml
├── urdf/
│   ├── robot.urdf.xacro            # 唯一入口：声明 arg + include + 装配
│   ├── common/materials.xacro      # 颜色常量 + 常用几何体惯量宏
│   ├── chassis/wheel.xacro         # 底盘本体与驱动轮/万向轮宏
│   ├── arm/arm6.xacro              # 6 轴臂宏（可传 DH 类参数）
│   └── sensors/lidar.xacro         # 各传感器一个宏文件，含 camera.xacro
└── launch/robot.launch.py          # xacro 展开 + 参数注入
```

### 5.2 展开数据流

```mermaid
flowchart LR
    A[robot.urdf.xacro] --> X[xacro 处理器]
    B[config/robot_v1.yaml] -->|launch 读取| L[launch 参数]
    L -->|映射为 mappings| X
    C[include 的分件] --> X
    X -->|stdout| U[展开后的 URDF 字符串]
    U -->|robot_description| RSP[robot_state_publisher]
    U -->|写入文件| F[out.urdf 用于 check_urdf]
    U --> G[Gazebo / MoveIt]
```

注意 `mappings`：launch 里把 YAML 读出的值作为 xacro 的 `mappings` 字典传入，等价于命令行 `wheel_separation:=0.45`。**这是“一份模板多机型”的落地点**，不是把参数写死在 xacro 里。

### 5.3 标签对照表

| 标签 | 作用 | 典型用法 | 误用后果 |
|---|---|---|---|
| `<xacro:arg>` | 外部接口，可带默认值 | `name="wheel_sep" default="0.45"` | 无默认值且未传 → 展开失败 |
| `<xacro:property>` | 内部常量/变量 | `value="${0.30/2}"` | 与 include 冲突 → 静默覆盖 |
| `<xacro:macro>` | 可复用片段 | `params="prefix side"` | 参数名与内部 property 同名 → 覆盖 |
| `<xacro:include>` | 内联其他文件 | `filename="common/xxx.xacro"` | 重复 include → 重复 link 定义报错 |
| `<xacro:if>` | 条件保留 | `value="${use_lidar}"` | 传字符串 `"false"` 被当 True |
| `${...}` | 数学/字符串求值 | `${pi/2}` | 裸字符串变量名 → 求值异常 |

## 6. 工程实现

### 6.1 入口文件（节选，可直接跑）

```xml
<?xml version="1.0"?>
<robot name="my_robot" xmlns:xacro="http://www.ros.org/wiki/xacro">

  <!-- ① 外部接口：全部带默认值，保证单独展开也能成功 -->
  <xacro:arg name="wheel_separation" default="0.45"/>
  <xacro:arg name="wheel_radius"     default="0.075"/>
  <xacro:arg name="use_lidar"        default="true"/>

  <!-- ② 内部常量：从 arg 取值后统一换算，后续不再重复换算 -->
  <xacro:property name="b" value="$(arg wheel_separation)"/>
  <xacro:property name="r" value="$(arg wheel_radius)"/>
  <xacro:property name="base_len" value="0.42"/>
  <xacro:property name="base_w"   value="${float(b) + 0.06}"/>

  <xacro:include filename="common/materials.xacro"/>
  <xacro:include filename="chassis/wheel.xacro"/>
  <xacro:include filename="sensors/lidar.xacro"/>

  <!-- ③ 底盘：尺寸全部由 property 推出 -->
  <link name="base_link">
    <visual>
      <geometry><box size="${base_len} ${base_w} 0.12"/></geometry>
      <material name="steel"/>
    </visual>
    <collision><geometry><box size="${base_len} ${base_w} 0.12"/></geometry></collision>
    <inertial>
      <mass value="8.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.04"/>
    </inertial>
  </link>

  <!-- ④ 一次调用生成左右轮：side 决定 y 的正负与关节名 -->
  <xacro:wheel prefix="left" side="1"/>
  <xacro:wheel prefix="right" side="-1"/>

  <!-- ⑤ 条件装配：use_lidar=false 时整段删除 -->
  <xacro:if value="$(arg use_lidar)">
    <xacro:lidar parent="base_link" xyz="0.12 0 0.16"/>
  </xacro:if>
</robot>
```

### 6.2 宏定义（`urdf/chassis/wheel.xacro`）

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="wheel" params="prefix side *origin">
    <link name="${prefix}_wheel_link">
      <visual>
        <origin rpy="${pi/2} 0 0"/>
        <geometry><cylinder radius="${r}" length="0.04"/></geometry>
      </visual>
      <collision><origin rpy="${pi/2} 0 0"/>
        <geometry><cylinder radius="${r}" length="0.04"/></geometry></collision>
      <inertial>
        <mass value="1.2"/>
        <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.001"/>
      </inertial>
    </link>

    <joint name="${prefix}_wheel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${prefix}_wheel_link"/>
      <origin xyz="0 ${side * b / 2} ${r}"/>
      <axis xyz="0 1 0"/>
      <dynamics damping="0.2" friction="0.0"/>
      <xacro:insert_block name="origin"/>
    </joint>
  </xacro:macro>
</robot>
```

逐字段解释：

- `params="prefix side *origin"`：`prefix` 用于生成不重名的 link/joint（`left_wheel_link`、`right_wheel_link`）；`side` 取 $\pm1$ 控制左右；`*origin` 前面的星号表示**块参数**（可插入一段 XML），`<xacro:insert_block>` 把它插到指定位置。块参数是 Xacro 里最容易被忽略的能力，它让宏既能给默认值又能被调用方覆盖。
- `${side * b / 2}`：`b` 是全局 property，宏内部可直接读——**这就是 4.3 节说的“作用域全局”**，方便但有覆盖风险。
- `${pi/2}`：`pi` 是内置常量。写成 `1.5708` 也行，但用 `pi/2` 表达“绕 x 转 90°”意图更清楚。
- `<axis xyz="0 1 0"/>`：左右轮都用 $+y$。若发现某一侧反转，先查运动学符号约定（见 [[01-机器人基础理论/06-机器人机构设计/移动机器人底盘构型]]），别急着改 axis。

### 6.3 真实系统落地

- **机械臂**：把 DH 表变成宏参数 `params="a alpha d theta_offset"`，循环调用 6 次。这样 URDF 与 DH 参数表**同源**，改 DH 即改模型，交叉验证才可信。
- **AMR**：把轮距、轮半径、底盘长宽、激光安装高度做成 4 个 `arg`，用一份 YAML 描述每个机型，CI 里对每个机型跑一次展开 + `check_urdf`。
- **多传感器**：每个传感器一个宏文件，用 `if` 控制装配，避免为“带不带相机”维护两份模型。

## 7. 实验（无硬件可复现）

**目标**：把第 100 篇手写 URDF 改造成参数化模板，验证两个变体都能展开且几何关系正确。**类型**：【仿真验证】。**环境**：Ubuntu + ROS 2，已装 `xacro`、`urdfdom`（提供 `check_urdf`）、`rviz2`。

**步骤 1：展开为纯 URDF**

```bash
xacro src/my_robot_description/urdf/robot.urdf.xacro \
      wheel_separation:=0.40 use_lidar:=false > /tmp/v1.urdf
check_urdf /tmp/v1.urdf
```

预期输出：`Successfully Parsed XML`，树里**没有** `lidar_link`，且 `left_wheel_joint` 的 origin `y=0.2`。

**步骤 2：换参数再展开并对比**

```bash
xacro src/my_robot_description/urdf/robot.urdf.xacro \
      wheel_separation:=0.50 use_lidar:=true > /tmp/v2.urdf
diff <(grep -o 'xyz="[^"]*"' /tmp/v1.urdf) <(grep -o 'xyz="[^"]*"' /tmp/v2.urdf)
```

预期：diff 只出现在轮子 `y`（0.2 → 0.25）与新增的雷达段，其他行完全一致。**若底盘宽度也跟着变了，说明 `base_w` 依赖了 `b`**——这可能是设计意图，也可能是意外耦合，要显式决定。

**步骤 3：可视化确认**：`ros2 launch my_robot_description robot.launch.py use_lidar:=true`。预期 RViz 里模型左右对称、轮子贴地（$z=r$）、雷达在底盘上方。

**成功判据**：① 两个变体都 `check_urdf` 通过；② 左右轮 `y` 绝对值相等符号相反；③ 轮心 $z$ 等于 `wheel_radius`；④ `use_lidar:=false` 时 TF 树里查不到 `lidar_link`。**停止方式**：`Ctrl+C`。

## 8. 测试与故障排查

### 8.1 判据

| 指标 | 定义 | 正常 | 异常含义 |
|---|---|---|---|
| 展开成功率 | 变体矩阵中能展开的比例 | 100% | 某变体缺 arg 默认值 |
| 结构等价性 | 展开后 link/joint 名集合与基线比对 | 差异=预期变体 | 意外的条件分支 |
| 对称性误差 | $\|y_L+y_R\|$ | < 1e-9 m | 宏里符号写错 |
| 落地误差 | 轮心 $z-r$ | < 1e-6 m | 半径与安装高度不同源 |
### 8.2 故障树

```mermaid
flowchart TD
    A[xacro 展开失败或结果异常] --> B{报错类型}
    B -->|name 'x' is not defined| C[property/arg 未定义或顺序在前]
    B -->|Invalid expression| D[${} 里裸字符串/语法错]
    B -->|duplicate link| E[include 两次或宏重复调用]
    B -->|展开成功但模型错| F[符号/单位/作用域覆盖]
```

### 8.3 三个真实故障模式

**故障 1：`xacro: error: name 'wheel_separation' is not defined`。** 层次：模板作用域。证据：报错行号指向 `${}` 或 `$(arg)`；检查是否把 `property` 写在使用点之后，或 `arg` 名与 `property` 名混用（`$(arg x)` 只能取 arg，取 property 要用 `${x}`）。验证：把 property 上移到文件顶部再展开。根因排序：定义顺序 > arg/property 混用 > include 未生效。

**故障 2：RViz 里左右轮一高一低（或一前一后）。** 层次：宏参数。证据：`grep 'wheel_joint' -A3 out.urdf` 对比两侧 origin。常见是 `${side*b/2}` 写成了 `${side*b}/2`（运算优先级没问题但 `side` 传成 `"left"` 字符串）或 `side` 没传导致 `${side*b}` 变成字符串拼接。验证：单独展开并打印 `side` 值。

**故障 3：加了 `<xacro:if>` 后 Gazebo 报找不到 `lidar_link`。** 层次：arg 布尔语义。证据：`$(arg use_lidar)` 传进来的是**字符串** `"false"`，在 Python 求值里非空字符串为真 → 条件恒成立或恒不成立，与直觉相反。验证：改用 `<xacro:if value="${use_lidar}">`（property 求值为 bool），或在 launch 里显式 `str(...).lower() == 'true'`。根因：**字符串与布尔的隐式转换**。

## 9. 常见误区

1. **“`property` 是常量，定义后不能改”** —— 错。后定义会覆盖先定义，这是特性也是陷阱：include 进来的文件若用了同名 property，会静默改掉你的值。命名加前缀。
2. **“`arg` 和 `property` 可以互换”** —— 错。`arg` 是对外接口（命令行/launch 可传），`property` 是内部变量（外部不可见）。对外暴露 `arg` 意味着承诺兼容，改名就是破坏性变更。
3. **“`${}` 里写字符串会自动加引号”** —— 错。`${type}` 会被当变量名求值；要字符串写 `'${type}'`。这是最高频的展开报错来源。
4. **“Xacro 会做循环优化”** —— 错。Xacro 是文本展开，10 次宏调用就是 10 份 XML；递归宏很容易把 600 行展开成几万行，Gazebo 解析会明显变慢。
5. **“展开后的 URDF 不用看”** —— 错。**永远保留一份展开产物做 code review 与 diff 回归**：模板写得再漂亮，展开出错才是真错，CI 里应保存 `out.urdf` 作为制品。

## 10. 自测与面试

**概念题**：`arg`、`property`、`macro params` 三者的作用域与生命周期分别是什么？ **答案**：`arg` 在整个展开过程只读、由外部传入、生命周期=一次展开，作用域全局；`property` 在展开过程中可变（后覆盖前）、作用域全局（含 include）；`macro params` 只在一次宏调用内有效，是**词法局部**，但与全局 property 同名时会遮蔽（shadowing）。推理要点：区分“谁能改、谁能看见、活多久”。

**原理题**：为什么“参数化后出错概率下降”？用公式说明。 **答案**：设一次改动需要同步 $m$ 处、每处遗漏概率 $p$，则不出错概率约 $(1-p)^m$。手写方案 $m=n_v$（每个变体一份），参数化方案 $m=1$（改一处模板或一处 YAML）。$n_v=6$、$p=0.05$ 时：手写约 $0.95^6\approx0.735$，参数化约 $0.95$。差别看似不大，但改动次数随项目进行累积，长期差距是指数级的。

**工程题**：如何给 Xacro 模板做回归测试？ **答案**：① 维护一个“变体矩阵” YAML（轮距 × 传感器组合）；② CI 对每个变体执行 `xacro` 展开并跑 `check_urdf`；③ 对展开结果做**结构化断言**（link 数量、关节 y 的对称性、轮心 z = r），而不是整文件字符串 diff（格式化噪音大）；④ 保存展开产物，PR 里人审 diff。要点：**测结构不测文本**。

**排障题**：`xacro` 命令成功、`check_urdf` 成功，但 Gazebo 里模型只有底盘没有轮子。查什么？ **答案**：`check_urdf` 只验证 XML 结构，不验证 Gazebo 是否接受。依次查：① 展开产物里 `wheel_link` 是否有 `<inertial>`（缺了 Gazebo 会静默丢弃该 link，而 `check_urdf` 不报错）；② `<gazebo>` 标签引用的 `reference` 名是否存在；③ mesh 路径是否用了 `package://` 且包已 install；④ Gazebo 控制台日志里的 `[Err]` 行——**Gazebo 的错误经常只在终端滚动日志里**。

## 11. 关联

- 前置：[[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]（被参数化的对象）、[[07-ROS与机器人仿真/01-ROS2基础/Launch与参数系统]]（`mappings` 注入）、[[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]（`$(find)` 与 install 规则）
- 下游：[[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]（展开产物进仿真）、[[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]（`<ros2_control>` 标签也常写在 xacro 里）、[[07-ROS与机器人仿真/07-机器人系统集成/MoveIt2运动规划框架]]（SRDF 的 link 名依赖展开结果）
- 协作：[[07-ROS与机器人仿真/06-Rviz2可视化/RViz2可视化与插件]]（验证展开后模型）、[[01-机器人基础理论/06-机器人机构设计/移动机器人底盘构型]]（轮距/轮径的物理含义）
- 跨模块：[[01-机器人基础理论/04-机器人运动学/标准DH参数法]]（把 DH 表变成宏参数后同源）
- 测试：[[12-综合项目与工程案例/01-学习型实验项目/ROS2差速机器人仿真项目]]（完整建模链路的落地练习）

## 12. 参考资料

- ROS 2 官方教程：*Using Xacro to clean up your code*，https://docs.ros.org/en/rolling/Tutorials/URDF/Using-Xacro-to-Clean-Up-a-URDF-File.html （访问日期 2026-12-03）
- Xacro 官方仓库与语法说明：https://github.com/ros/xacro （访问日期 2026-12-03；可用内置函数清单**以官方文档为准**）
- ROS 2 官方文档：*launch 的 xacro 集成*，https://docs.ros.org/en/rolling/Tutorials/Intermediate/Launch/Using-Event-Handlers.html （访问日期 2026-12-03；具体 API 以发行版为准）
