SLAM
为同步定位与建图
（Simultaneous Localization and Mapping）

无预设地图 无场地学习
依靠多传感器
在调整pose的同时
同时构建地图

![[附件/Pasted image 20261125094115.png]]


---
slam toolbox
```zsh
sudo apt update

sudo apt install ros-humble-slam-toolbox

sudo apt install ros-humble-navigation2ros-humble-nav2-bringup

sudo apt install ros-humble-teleop-twist-keyboard

```



slam建图
```zsh
#终端1：
ros2 launch slam_toolbox online_sync_launch.py

#终端2：
ros2 run teleop_twist_keyboard_twist_keyboaed
```




rviz
**Robot VIsualiZer**（机器人可视化工具）





用匹配与回环残差定位地图重影，见 [[000-for_job/02-机器人/08-感知、定位与导航/02-SLAM基础/SLAM工程原理|SLAM工程原理]]。


## 隔离前端

先用 [[08-感知、定位与导航/01-机器人感知/点云配准ICP|ICP]] 验证相对位姿方向、重叠不足和保守退化门限，再用同一段回放区分配准失败与回环错误。
