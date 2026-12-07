---
type: knowledge
domain: 07-ROS与机器人仿真
status: learning
updated: 2026-12-03
---
# ROS2 通信与 TF2

## 学习前置

能运行 talker/listener 并理解坐标变换，见 [[02-数学基础/02-线性代数/旋转与齐次变换|旋转与齐次变换]]。

## 1. 接口为什么必须显式

机器人模块之间传递的不是抽象“数据”，而是带类型、单位、时间、坐标和失效语义的消息。接口不清晰时，接收方可能把毫米当米、把传感器时间当系统接收时间，或者在 TF 不可用时继续执行。

## 2. Topic、Service、Action 的选择

- Topic 是持续流，适合 `/scan`、`/imu`、`/odom` 和状态。
- Service 是短请求，适合查询参数或一次性触发校准，不适合长时间任务。
- Action 支持目标、反馈、结果和取消，适合导航、抓取和长动作。

已有分解：[[07-ROS与机器人仿真/00-ROS与仿真/01-框架和概念/ros2/4.动作action]]。

## 3. QoS 的工程含义

可靠性决定丢包后的重传策略，历史深度决定队列容量，durability 决定新订阅者能否拿到旧数据，deadline 用于检测发布是否按期到达。高频传感器若使用过深可靠队列，可能把延迟越积越大。控制命令若需要新鲜数据，应设置有效期并在超时进入安全状态。

## 4. TF2 的时间和方向

对于查询 `T_map_base(t)`，TF2 需要在时间 `t` 上找到一条从 `base` 到 `map` 的链。静态外参使用静态发布器，动态位姿需要连续广播。所有 frame 名称必须全局唯一。

工程检查命令：

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /tf_static --qos-durability transient_local
```

## 5. 最小故障实验

1. 正常发布 `map→odom→base_link`。
2. 删除中间变换，观察 RViz 和查询报错。
3. 把时间戳改成未来值，观察 extrapolation。
4. 交换父子 frame，检查位姿方向。
5. 恢复正确变换并回放 rosbag，确认错误消失。

## 6. 关联

- 数学：[[02-数学基础/02-线性代数/旋转与齐次变换]]
- ROS2：[[00-ROS2系统教程]]
- 控制：[[06-机器人控制与算法/00-机器人控制与状态估计]]
- 测试：[[10-机器人测试与验证/00-机器人测试体系]]

