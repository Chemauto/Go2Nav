# WPR系列机器人ROS2仿真工具

## 介绍课程
Bilibili: [机器人操作系统 ROS2 入门教材](https://www.bilibili.com/video/BV1oz421v7tB)  
Youtube: [机器人操作系统 ROS2 入门教材](https://www.youtube.com/watch?v=j0foOvBqQTc)

## 配套教材书籍
《机器人操作系统（ROS2）入门与实践》  
![视频课程](./media/book_1.jpg)
淘宝链接：[《机器人操作系统（ROS2）入门与实践》](https://world.taobao.com/item/820988259242.htm)

## 当前工作区已验证环境

- ROS 2 Jazzy
- Gazebo Harmonic
- Ubuntu 24.04

> 说明：仓库最初面向 Humble 编写，但当前这个工作区里的 `slam.launch.py` 和 `navigation.launch.py` 已按 Jazzy + Harmonic 调整。
> 当前支持 `Scene0` 到 `Scene4`，默认场景是 `Scene0`。

## 使用说明

### 一、 启智ROS机器人
1. 获取源码:
```
cd ~/ros2_ws/src/
git clone https://github.com/6-robot/wpr_simulation2.git
```
2. 安装依赖项:  
ROS2 Humble (Ubuntu 22.04)
```
cd ~/ros2_ws/src/wpr_simulation2/scripts
./install_for_humble.sh
```
3. 编译
```
cd ~/ros2_ws
colcon build --symlink-install
```

简单场景:
```
ros2 launch wpr_simulation2 wpb_simple.launch.py 
```
![wpb_simple pic](./media/wpb_simple.png)

SLAM环境地图创建:
```
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene0
ros2 run rqt_robot_steering rqt_robot_steering 
```
![wpb_gmapping pic](./media/wpb_gmapping.png)

Navigation导航:
```
ros2 launch wpr_simulation2 navigation.launch.py scene:=Scene0
```
![wpb_navigation pic](./media/wpb_navigation.png)

## 从建图到保存地图再到导航的完整流程

下面这套流程基于当前工作区实测通过的 Jazzy + Harmonic 配置。

### 1. 编译并加载环境

以下命令假设你的工作区是 `~/work/Ros2Project/ros2_ws`。如果你的工作区路径不同，请把 `WS` 改成自己的路径。

```bash
export WS=~/work/Ros2Project/ros2_ws
cd $WS
colcon build --packages-select wpr_simulation2
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
```

### 2. 启动建图

```bash
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene0
```

这个 launch 会同时启动：

- Gazebo 仿真环境
- 机器人模型
- 激光雷达桥接
- `slam_toolbox`
- RViz

如果要切换场景，把 `scene:=Scene0` 改成 `scene:=Scene1` 到 `scene:=Scene4` 即可。

### 3. 打开一个新终端控制机器人移动

```bash
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
ros2 run rqt_robot_steering rqt_robot_steering
```

然后在 `rqt_robot_steering` 里缓慢驾驶机器人，把房间主要区域都走一遍，尽量做到：

- 把每个房间和走廊都扫到
- 经过门口时放慢速度
- 最后回到起点附近做一次闭环

### 4. 保存地图

建图效果满意后，在新的终端里执行：

```bash
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f $WS/src/wpr_simulation2/maps/Scene3
```

例如保存 `Scene3` 的地图时，上面的命令会生成并覆盖：

- `wpr_simulation2/maps/Scene3.pgm`
- `wpr_simulation2/maps/Scene3.yaml`

场景地图建议按 `SceneN` 命名保存，这样 `navigation.launch.py` 才能直接对应读取。

### 5. 关闭建图并重新编译

先把 `slam.launch.py`、`rqt_robot_steering`、Gazebo 和 RViz 全部关掉，然后重新编译一次：

```bash
cd $WS
colcon build --packages-select wpr_simulation2
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
```

之所以要重新编译，是因为导航读取的是安装后的 `maps/`，也就是 `install/wpr_simulation2/share/wpr_simulation2/maps/` 里的地图文件。

### 6. 启动导航

导航也要显式指定场景，例如：

```bash
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
ros2 launch wpr_simulation2 navigation.launch.py scene:=Scene0
```

`navigation.launch.py` 会查找对应的 `maps/SceneN.yaml` 和 `maps/SceneN.pgm`；如果这两个文件还不存在，启动时会直接报错。

### 7. 在 RViz 里执行导航

如果机器人没有自动对齐到正确位置：

1. 点击 `2D Pose Estimate`
2. 在地图上给机器人设置当前实际位置和朝向
3. 等待 `AMCL` 稳定几秒

然后开始导航：

1. 点击 `Nav2 Goal`
2. 在地图上选目标点和目标朝向
3. 观察机器人是否开始规划和运动

### 8. 常见注意事项

- `slam.launch.py` 和 `navigation.launch.py` 不要同时运行。
- 如果你切换过多次建图和导航，先确认旧的 Gazebo、RViz、`ros2 launch` 进程都已经退出。
- 当前 `navigation.launch.py` 的 Gazebo 出生点已经调整到房间内，默认是靠近 SLAM 起点的位置。
- 如果导航时地图和机器人位姿对不上，优先先用 `2D Pose Estimate` 手动校正一次，而不是直接反复点 `Nav2 Goal`。
