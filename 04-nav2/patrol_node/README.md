# 自动巡逻节点运行说明（选做）

## 依赖

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic
- Nav2
- TurtleBot3 Gazebo
- Python 3
- rclpy
- nav2_msgs
- action_msgs
- PyYAML

检查 Python 依赖：

```bash
source /opt/ros/humble/setup.bash

/usr/bin/python3 -c "import rclpy; import yaml; from nav2_msgs.action import NavigateToPose; print('依赖检查成功')"
```

## 构建命令

采用 Python 实现，直接通过系统 Python 解释器运行，
不使用 colcon build 进行构建。

### 1. 启动 Gazebo 和 Nav2

终端 A：

```bash
./start_nav2.sh headless:=True use_rviz:=False use_sim_time:=True
```

### 2. 初始化机器人定位

终端 B：

```bash
source /opt/ros/humble/setup.bash

/usr/bin/python3 init_pose.py
```

init_pose.py 仅用于机器人处于默认出生位置时的初始定位。
也可以在 RViz 中使用 2D Pose Estimate 完成定位。

确认导航节点处于 active 状态：

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
```

### 3. 启动 RViz

终端 C：

```bash
source /opt/ros/humble/setup.bash

rviz2 -d nav2_light.rviz --ros-args -p use_sim_time:=true
```

使用 NVIDIA 独立显卡：

```bash
unset LIBGL_ALWAYS_SOFTWARE

__NV_PRIME_RENDER_OFFLOAD=1 \
__GLX_VENDOR_LIBRARY_NAME=nvidia \
rviz2 -d nav2_light.rviz \
--ros-args -p use_sim_time:=true
```

### 4. 运行自动巡逻节点

终端 B：

正常巡逻：

```bash
/usr/bin/python3 patrol_node/patrol.py \
--ros-args \
-p use_sim_time:=true \
-p config_file:=config/waypoints_normal.yaml
```

修改配置后的巡逻：

```bash
/usr/bin/python3 patrol_node/patrol.py \
--ros-args \
-p use_sim_time:=true \
-p config_file:=config/waypoints_modified.yaml
```

不可达点失败处理：

```bash
/usr/bin/python3 patrol_node/patrol.py \
--ros-args \
-p use_sim_time:=true \
-p config_file:=config/waypoints_failure.yaml
```

## 点位配置与使用方法

巡逻点使用 YAML 文件进行配置。

每个点位包含以下属性：

| 属性 | 含义 |
|---|---|
| name | 点位名称 |
| x | map 坐标系下的 X 坐标，单位 m |
| y | map 坐标系下的 Y 坐标，单位 m |
| yaw | 目标朝向，单位 rad |

配置示例：

```yaml
waypoints:
  - name: A
    x: 1.101344
    y: 1.948600
    yaw: 0.0

  - name: B
    x: -1.814702
    y: 0.109479
    yaw: 0.0
```

程序按照 YAML 中点位的排列顺序依次发送导航目标。

修改点位坐标、增加点位或改变巡逻顺序时，
只需要修改 YAML 文件，无需修改 Python 源码。

本实验提供三组配置：

| 配置文件 | 巡逻顺序 | 实际实验结果 |
|---|---|---|
| waypoints_normal.yaml | A → B → C | 成功 3/3 |
| waypoints_modified.yaml | C → A → D → B | 成功 4/4 |
| waypoints_failure.yaml | A → F → C | A 成功，F 失败，C 不执行 |

## 失败处理策略

巡逻节点使用 NavigateToPose Action Client，
通过 /navigate_to_pose 向 Nav2 发送导航目标。

程序等待当前目标的最终 Action Result，
而不是仅根据目标是否被 Action Server 接受判断导航成功。

- SUCCEEDED：记录当前点位成功，继续执行下一点位。
- ABORTED：记录导航失败，停止巡逻。
- CANCELED：记录导航取消，停止巡逻。
- 目标被拒绝：记录失败，停止巡逻。
- Action Server 不可用：等待超时后停止巡逻。
- 配置文件异常：输出异常信息并退出。

本节点采用遇到失败立即终止的策略，
不对失败点进行无限重试，避免在定位异常、
路径不可达等情况下继续执行后续任务。

在不可达点实验中，机器人成功到达 A 点，
随后 F 点返回 ABORTED，程序正确终止巡逻，
未继续向 C 点发送导航目标。

## 实验录像

- [正常巡逻](../videos/patrol_normal.mp4)
- [修改配置巡逻](../videos/patrol_modified.mp4)
- [不可达点失败处理](../videos/patrol_failure.mp4)

## 实验日志

- [正常巡逻日志](../evidence/patrol_normal_success.log)
- [修改配置巡逻日志](../evidence/patrol_modified.log)
- [失败处理日志](../evidence/patrol_failure.log)
