---
type: algorithm
domain: 06-机器人控制与算法
status: learning
updated: 2026-12-03
---
# PID 控制器

## 1. 问题背景

以轮速控制为例，目标速度来自导航或轨迹规划，编码器提供实际速度。电机负载、电池电压和摩擦会使实际速度偏离目标。PID 用误差反馈生成控制命令，适合模型不完备但需要稳定闭环的场景。

## 2. 公式与每一项的意义

$$
u_k=K_pe_k+I_k+K_d\frac{e_k-e_{k-1}}{\Delta t}
$$
$$
I_k=I_{k-1}+K_ie_k\Delta t
$$

- `e_k`：目标减测量，必须明确单位和符号。
- `Kp`：当前误差到输出的比例，太小响应慢，太大容易振荡。
- `Ki`：误差随时间的累积权重，抵消重力、摩擦等恒定偏差。
- `Kd`：误差变化率的权重，提供预测性阻尼，但放大高频噪声。
- `Δt`：真实采样周期，不能假设线程恰好按时运行。

连续公式离散化使用矩形积分和后向差分。若执行器输出受限，积分可能继续累加，误差反向后仍然推向饱和，这叫积分饱和。

## 3. 实现骨架

```python
def pid_step(target, measured, state, dt, limits):
    error = target - measured
    derivative = (error - state.previous_error) / dt
    candidate_integral = state.integral + error * dt
    unsaturated = state.kp * error + state.ki * candidate_integral + state.kd * derivative
    output = max(limits.low, min(limits.high, unsaturated))
    if output == unsaturated or (output == limits.high and error < 0) or (output == limits.low and error > 0):
        state.integral = candidate_integral
    state.previous_error = error
    return output
```

代码展示了条件积分。实际系统还应对 `dt<=0`、传感器无效和急停处理。

## 4. 调参与实验

1. 关闭积分和微分，确认误差符号和输出方向。
2. 增大 `Kp` 直到响应足够快但未持续振荡。
3. 加入少量 `Ki` 消除稳定偏差，观察饱和时间。
4. 需要阻尼时加入滤波后的微分项。
5. 用阶跃、负载变化、目标反向和通信延迟测试。

## 5. 指标与故障

- 稳态误差：稳定窗口内目标与测量的平均差。
- 超调：首次峰值超过目标的幅度。
- 稳定时间：进入并保持在误差带内的时间。
- 饱和比例：输出处于上下限的样本比例。

常见根因包括符号反转、单位不一致、控制周期抖动、编码器方向错误、积分未复位、微分噪声和驱动器内部环叠加。

## 6. 关联

- 前置：[[02-数学基础/00-面向机器人的数学基础]]
- 上游：[[04-硬件与传感器/00-机器人传感器与计算平台]]
- 系统：[[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]
- 测试：[[10-机器人测试与验证/00-机器人测试体系]]

