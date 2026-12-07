# Gazebo

> 早期草稿：Gazebo 仿真入口。

## 关键要点

- 世界文件（world）定义光照、物理与模型；模型（model）定义几何、惯量与插件。
- 机器人通过 URDF/SDF 描述，
obot_state_publisher 发布静态 TF。
- 物理步长与实时因子影响稳定性与速度。
- 常见问题：模型下坠（惯量错）、传感器无数据（插件/桥接错）、TF 断链（frame 名不一致）。

完整教材：[[07-ROS与机器人仿真/05-Gazebo仿真/Gazebo仿真架构与ros_gz]]；模型见 [[07-ROS与机器人仿真/04-机器人模型/URDF模型与关节定义]]。
## 备注

- 模型不显示先查 
obot_state_publisher 与 TF。
- 传感器无数据先查插件与 
os_gz_bridge 话题映射。
