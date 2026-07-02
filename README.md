# ROS2 LaserScan Obstacle Avoidance

基于 ROS2 Jazzy、C++、TurtleBot3 和二维激光雷达实现的反应式自主避障学习项目。

节点订阅 `/scan` 激光雷达数据，将扫描区域划分为正前方、左侧和右侧，并向 `/cmd_vel` 发布速度命令。当前版本加入了状态机、空间滤波、时间滤波、滞回控制、参数配置、转弯超时保护和无有效数据停车逻辑。

> 本项目用于学习 ROS2 C++ 工程开发与移动机器人基础控制，不是完整的 SLAM 或 Nav2 导航系统。

## 功能

- 订阅 `sensor_msgs/msg/LaserScan`
- 发布 `geometry_msgs/msg/TwistStamped`
- 计算正前方、左侧和右侧扇区的最小距离
- 比较左右空间并选择转弯方向
- 使用状态机控制机器人：
  - `GO_STRAIGHT`
  - `TURN_LEFT`
  - `TURN_RIGHT`
- 空间滤波：
  - 单帧内连续多个相邻激光点确认障碍物
- 时间滤波：
  - 连续多帧确认障碍物
- 滞回控制：
  - 使用不同阈值进入和退出避障状态
- 转弯超时保护
- 扫描扇区无有效数据时停车
- 使用 YAML 管理参数
- 使用 Launch 启动节点并加载参数
- 使用 Shell 脚本完成编译和运行

## 项目演示

建议在完成测试后补充 GIF、截图或视频链接：

```text
media/
├── obstacle_avoid_demo.gif
└── rviz_screenshot.png
```

示例：

```markdown
![Obstacle Avoidance Demo](media/obstacle_avoid_demo.gif)
```

## 开发环境

- Ubuntu 24.04
- ROS2 Jazzy
- C++17
- TurtleBot3 Burger
- Gazebo
- `ament_cmake`

## 目录结构

```text
my_first_ros2_pkg/
├── config/
│   └── obstacle_avoid.yaml
├── launch/
│   └── obstacle_avoid.launch.py
├── src/
│   └── my_obstacle_avoid_v2.cpp
├── scripts/
│   └── build_and_run.sh
├── CMakeLists.txt
├── package.xml
└── README.md
```

## ROS2 接口

### 订阅话题

```text
/scan
```

消息类型：

```text
sensor_msgs/msg/LaserScan
```

### 发布话题

```text
/cmd_vel
```

消息类型：

```text
geometry_msgs/msg/TwistStamped
```

## 控制流程

```text
接收 LaserScan
-> 检查前、左、右扇区有效数据
-> 计算各扇区最小距离
-> 对前方数据进行空间滤波
-> 对检测结果进行时间滤波
-> 比较左右可用空间
-> 进入 TURN_LEFT 或 TURN_RIGHT
-> 检查滞回退出条件和转弯超时
-> 环境安全后恢复 GO_STRAIGHT
```

## 参数配置

参数文件位于：

```text
config/obstacle_avoid.yaml
```

示例：

```yaml
obstacle_avoid:
  ros__parameters:
    forward_speed: 0.15
    turn_speed: 0.25
    max_turn_time: 2.0
```

当前参数：

| 参数 | 作用 | 示例值 |
|---|---|---:|
| `forward_speed` | 直线运动速度 | `0.15` |
| `turn_speed` | 转弯角速度 | `0.25` |
| `max_turn_time` | 单次转弯最大时间 | `2.0` |

后续可以继续参数化：

- `stop_distance`
- `clear_distance`
- `side_clear_distance`
- 前方和侧方扇区角度
- 空间滤波连续点数
- 时间滤波连续帧数

## 安装与编译

创建工作空间：

```bash
mkdir -p ~/robot_ws/src
cd ~/robot_ws/src
```

克隆仓库：

```bash
git clone <你的仓库地址>
```

编译：

```bash
cd ~/robot_ws

source /opt/ros/jazzy/setup.bash

colcon build --packages-select my_first_ros2_pkg

source install/setup.bash
```

## 运行

先启动 TurtleBot3 Gazebo 仿真：

```bash
export TURTLEBOT3_MODEL=burger

ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

在另一个终端加载环境并启动避障节点：

```bash
cd ~/robot_ws

source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch my_first_ros2_pkg obstacle_avoid.launch.py
```

## 编译运行脚本

`scripts/build_and_run.sh` 基本结构：

```bash
#!/bin/bash

set -e

cd ~/robot_ws

source /opt/ros/jazzy/setup.bash

colcon build --packages-select my_first_ros2_pkg

source install/setup.bash

ros2 launch my_first_ros2_pkg obstacle_avoid.launch.py
```

添加执行权限：

```bash
chmod +x scripts/build_and_run.sh
```

运行：

```bash
./scripts/build_and_run.sh
```

该脚本默认工作空间位于：

```text
~/robot_ws
```

如果工作空间路径不同，需要修改脚本中的路径。

## 查看参数

列出节点参数：

```bash
ros2 param list /obstacle_avoid
```

查看参数值：

```bash
ros2 param get /obstacle_avoid forward_speed
```

临时修改参数：

```bash
ros2 param set /obstacle_avoid forward_speed 0.18
```

当前程序在节点构造时将参数读取到成员变量中，因此运行时修改参数后，控制变量不一定自动更新。现阶段建议修改 YAML 后重新启动节点。

## 核心实现

### 空间滤波

在同一帧 LaserScan 中，要求连续多个相邻点低于停止距离，减少单个异常激光点造成的误判。

### 时间滤波

只有连续多帧都确认存在障碍物，才正式切换到转弯状态。

### 状态机

机器人根据当前状态执行不同控制逻辑，避免每一帧都重新选择左右方向造成振荡。

### 滞回控制

使用 `stop_distance` 进入避障状态，使用更大的 `clear_distance` 退出避障状态，减少临界距离附近的反复切换。

### 转弯超时

进入转弯状态时记录开始时间。转弯超过 `max_turn_time` 后停车，避免机器人无限旋转。

### 有效数据检查

只有有限且位于 `range_min` 与 `range_max` 之间的数据才被视为有效距离。如果需要使用的扫描扇区没有有效数据，机器人停车并输出警告日志。

## 当前限制

- 当前算法属于局部反应式避障，不进行全局路径规划。
- 不包含建图、定位和目标点导航。
- 只有前方扇区使用连续点空间滤波。
- 暂未实现 `/scan` 完全停止发布后的 watchdog。
- 二维激光雷达无法可靠识别扫描平面之外的低矮、悬空和负障碍物。
- 在复杂环境中仍可能出现局部振荡或碰撞。

## 后续计划

- 增加 LaserScan watchdog 定时器
- 将全部阈值和扇区角度参数化
- 增加运行时参数更新回调
- 改进左右侧距离滤波
- 使用 rosbag 进行重复测试
- 补充 Gazebo、RViz 演示截图和视频
- 学习 SLAM 与 Nav2

## 项目状态

当前版本作为 ROS2 基础学习阶段的项目节点，主要用于展示：

- ROS2 C++ 节点开发
- Publisher 与 Subscriber
- LaserScan 数据处理
- 状态机控制
- 基础传感器滤波
- Parameter 与 YAML 配置
- Launch 与 CMake 集成
- 日志与问题排查

## License

本项目目前用于个人学习与作品集展示。
