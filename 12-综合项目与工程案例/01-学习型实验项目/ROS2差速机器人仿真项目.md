---
type: project
domain: 12-综合项目与工程案例
level: intermediate
status: active
updated: 2026-12-03
---
# ROS2 差速机器人仿真项目

> 项目目标：从零搭出一个“能键盘遥控、有里程计、TF 正确、能在 RViz2 里看见、能用 rosbag 复现”的差速机器人仿真系统。
> 这是后续 SLAM、Nav2、MoveIt2 项目的**地基**；地基不稳，后面所有现象都无法解释。

## 1. 为什么先做这个项目

新手常见困境：直接跑别人的 SLAM/Nav2 包，能启动但不知道每个节点在干什么，一报错就卡住。

这个小项目把机器人系统拆成六个可验证环节：

1. 机器人模型（URDF/Xacro）—— 机器人长什么样、关节怎么动。
2. 仿真世界（Gazebo）—— 物理、传感器、时钟。
3. 驱动与控制（ros2_control 或差速插件）—— 轮子怎么转。
4. 里程计（odom）—— 走了多远、转了多少。
5. 坐标变换（TF）—— map/odom/base_link/lidar 的关系。
6. 可观测性（RViz2 + rosbag2 + CLI）—— 怎么看见、怎么复现。

完成标准不是“跑起来了”，而是**能画出节点-话题-TF 图，并能人为制造一个故障再定位它**。

## 2. 前置知识

- Linux 与命令行：[[03-编程与开发基础/01-Linux/Linux文件系统与权限]]
- ROS2 架构：[[07-ROS与机器人仿真/01-ROS2基础/ROS2架构与DDS发现机制]]
- 话题与 QoS：[[07-ROS与机器人仿真/01-ROS2基础/话题发布订阅与消息类型]]、[[07-ROS与机器人仿真/01-ROS2基础/QoS策略与可靠性]]
- URDF/Xacro：[[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]、[[07-ROS与机器人仿真/04-机器人模型/Xacro参数化建模]]
- TF2：[[07-ROS与机器人仿真/02-ROS2进阶/TF2坐标树与时间旅行]]
- Gazebo：[[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]
- ros2_control：[[07-ROS与机器人仿真/07-机器人系统集成/ros2_control框架]]
- 差速运动学：[[06-机器人控制与算法/04-移动机器人控制/差速与阿克曼运动学]]

## 3. 系统架构

```mermaid
flowchart TB
  subgraph 输入
    KEY[teleop_twist_keyboard] -->|cmd_vel| CTRL
  end
  subgraph 控制
    CTRL[diff_drive_controller] -->|wheel cmd| HW[Gazebo 差速驱动插件]
    HW -->|joint state| JS[joint_state_broadcaster]
  end
  subgraph 仿真
    HW --> GAZ[Gazebo 世界]
    GAZ -->|/scan| LIDAR[LiDAR 传感器]
    GAZ -->|/imu| IMU[IMU 传感器]
    GAZ -->|/clock| CLK[仿真时钟]
  end
  subgraph 状态
    JS --> ODOM[odom 计算]
    ODOM -->|/odom| TF[TF 广播]
    LIDAR --> RV[RViz2]
    TF --> RV
  end
  subgraph 记录
    ROSBAG[rosbag2 记录] --- TF
    ROSBAG --- LIDAR
  end
```

坐标树（必须能背下来）：

```
map → odom → base_footprint → base_link → {laser_link, imu_link, wheel_left_link, wheel_right_link}
```

- `map→odom`：定位模块（SLAM/AMCL）发布；本阶段可以没有。
- `odom→base_footprint`：里程计发布，**连续但不准**。
- `base_link→传感器`：静态 TF，由 URDF + robot_state_publisher 发布。

## 4. 分步实现

### 4.1 创建包

```bash
mkdir -p ~/robot_ws/src && cd ~/robot_ws/src
ros2 pkg create --build-type ament_cmake my_diffbot --dependencies rclcpp robot_state_publisher xacro
```

预期：生成 `package.xml`、`CMakeLists.txt`、`include/`、`src/`。失败先看 `ros2 pkg` 是否可用、工作空间是否 source。

### 4.2 写 Xacro 模型

关键片段（差速底盘）：

```xml
<xacro:property name="wheel_radius" value="0.05"/>
<xacro:property name="wheel_separation" value="0.32"/>

<link name="base_link">
  <visual><geometry><box size="0.4 0.3 0.15"/></geometry></visual>
  <collision><geometry><box size="0.4 0.3 0.15"/></geometry></collision>
  <inertial>
    <mass value="5.0"/>
    <inertia ixx="0.05" iyy="0.06" izz="0.08" ixy="0" ixz="0" iyz="0"/>
  </inertial>
</link>

<joint name="left_wheel_joint" type="continuous">
  <parent link="base_link"/><child link="left_wheel_link"/>
  <origin xyz="0 0.16 -0.05" rpy="-1.5708 0 0"/>
  <axis xyz="0 0 1"/>
</joint>
```

逐项解释：

- `wheel_radius`/`wheel_separation`：后面差速控制器与里程计必须用同一组值，**不一致会导致走偏**。
- `inertial`：Gazebo 需要质量和惯量，否则物体会飘或抖动。
- `continuous`：轮子连续转动，不设限位。
- `origin rpy`：把圆柱轮子的轴从 z 转到 y，否则轮子是“立着的”。

### 4.3 配置 Gazebo 差速驱动

用 `ros_gz` 的 `DiffDrive` 插件（或 `ros2_control` 的 `diff_drive_controller`，二选一，不要混用）：

```xml
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
  <left_joint>left_wheel_joint</left_joint>
  <right_joint>right_wheel_joint</right_joint>
  <wheel_separation>0.32</wheel_separation>
  <wheel_radius>0.05</wheel_radius>
  <topic>cmd_vel</topic>
  <odom_topic>odom</odom_topic>
  <tf_topic>tf</tf_topic>
  <frame_id>odom</frame_id>
  <child_frame_id>base_footprint</child_frame_id>
</plugin>
```

参数解释：

| 参数 | 作用 | 不一致的后果 |
|---|---|---|
| wheel_separation | 轮距 | 原地转角度错误 |
| wheel_radius | 轮半径 | 直线距离比例错误 |
| frame_id | 里程计父坐标系 | TF 树断裂 |
| child_frame_id | 机器人基座 | RViz2 不显示 |

### 4.4 启动文件

```python
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('my_diffbot')
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': open(os.path.join(pkg,'urdf','diffbot.urdf')).read()}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                        '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
                        '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                        '/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock']),
    ])
```

解释：`parameter_bridge` 的 `@` 表示双向，`]` 表示单向。桥接方向写错，话题就“有名字没数据”。

### 4.5 运行

```bash
cd ~/robot_ws && colcon build --symlink-install
source install/setup.bash
ros2 launch my_diffbot bringup.launch.py
```

另开终端：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run rviz2 rviz2
```

RViz2 设置：Fixed Frame = `odom`，添加 RobotModel、LaserScan、TF。

## 5. 验证：怎么判断真的对了

| 检查 | 命令 | 通过标准 |
|---|---|---|
| 节点图 | `ros2 node list` | 有 robot_state_publisher、bridge、gz |
| 话题频率 | `ros2 topic hz /scan` | 约 10 Hz（与配置一致） |
| 里程计 | `ros2 topic echo /odom` | 前进时 x 增大，转向时 yaw 变化 |
| TF 树 | `ros2 run tf2_tools view_frames` | 无断链、无多父节点 |
| 静态 TF | `ros2 run tf2_ros tf2_echo base_link laser_link` | 数值与 URDF 一致 |
| 方向 | 遥控前进 | 机器人朝车头方向走，不是横着走 |

## 6. 故障注入实验（这个项目最重要的部分）

### 6.1 故障 A：轮距写错

把 `wheel_separation` 从 0.32 改成 0.40，重新启动，原地转 360°。

预期：RViz2 中机器人转的角度与实际不符（odom 认为转了更多/更少），TF 与激光扫描出现旋转偏差。

排查：对比 URDF 与实际插件参数；用 `ros2 param dump` 检查；看 `odom` 的 yaw 与 Gazebo 真值（`/gz/pose` 或 GUI）。

### 6.2 故障 B：TF 时间戳错

把 `odom` 的 `frame_id` 写成 `map`，或在桥接中丢失 `/clock`。

预期：`tf2_echo` 报 "extrapolation into the future" 或 TF 树断链。

排查：`ros2 topic echo /clock` 是否有数据；`view_frames` 看树；检查 `use_sim_time`。

### 6.3 故障 C：QoS 不匹配

把 `/scan` 订阅端设为 RELIABLE，发布端为 BEST_EFFORT。

预期：RViz2 能看到话题名但没有数据，`ros2 topic info -v /scan` 显示 QoS 不兼容。

排查：`ros2 topic info -v`；改成 sensor data QoS。

## 7. 测试与指标

| 指标 | 方法 | 通过标准 |
|---|---|---|
| 直线 1 m 误差 | 遥控前进，读 odom | < 2 cm（仿真） |
| 原地 360° 误差 | 转一圈读 yaw | < 2° |
| 激光频率 | `ros2 topic hz` | 10 ± 1 Hz |
| TF 延迟 | `tf2_monitor` | < 50 ms |
| bag 回放一致性 | 录制后回放，对比轨迹 | 轨迹重合 |

## 8. 复盘与下一步

- 本项目只到“能动、能看、能复现”，还没有定位与导航。
- 下一步：[[12-综合项目与工程案例/02-仿真项目/激光SLAM建图项目]]
- 再下一步：[[12-综合项目与工程案例/02-仿真项目/Nav2自主导航项目]]

**复盘问题**：

1. 如果机器人走直线偏，你先查哪三个参数？
2. TF 树里为什么不能有多个父节点？
3. 为什么 `map→odom` 不应该由里程计发布？

## 9. 关联

- ROS2 基础：[[07-ROS与机器人仿真/00-ROS2系统教程]]
- 差速运动学：[[06-机器人控制与算法/04-移动机器人控制/差速与阿克曼运动学]]
- 里程计：[[04-硬件与传感器/05-编码器与里程计/轮式里程计与标定]]
- 测试：[[10-机器人测试与验证/06-系统集成测试/系统集成与端到端测试]]
- 总路线：[[12-综合项目与工程案例/02-仿真项目/00-综合项目路线]]
