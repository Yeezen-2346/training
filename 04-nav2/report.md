# Nav2 作业报告

- 姓名：陈宜桢
- 学号：26307034
- 完成的作业项：A、B、C、D、选做

## A. 跑通导航与动态避障观察

### 基础导航
#### 1.截图
![A1 基础导航实验](images/A1_navigation.png)

图 A1：包含地图、目标、全局路径和机器人的 RViz 截图。

#### 2.问答
启动后需要先点击 `2D Pose Estimate`，为 AMCL 提供机器人在全局地图中的初始位置和朝向，使其能够结合激光雷达与地图数据完成定位。若未初始化，Nav2 可能无法建立正确的 `map → odom` 坐标变换，从而导致实验失败。

### 动态放障
因为很卡，所以一是用 nav2_light.rviz 配置文件启动 RViz，降低图形渲染负担，避免 RViz 卡死；二是用独显启动。
所以后来的截图和基础导航的不一样。

#### 1. 添加障碍物前


![添加障碍物前](images/A2_before.png)


#### 2. 添加障碍物后


![动态障碍物与路径重规划](images/A2_dynamic_obstacle.png)


#### 3. 发生的不正常变化和正常变化

##### 1.不正常变化
重新规划了路径，避开了障碍物，但机器人一直在原地旋转、无法继续前进，控制器多次报错： `Failed to make progress` 。

下达指令： `/cmd_vel` 和 `/odom`，发现机器人实际角速度约为 0.0494 rad/s，线速度接近零。

系统采用 `SimpleProgressChecker` 进度检查器和 `DWBLocalPlanner` 局部规划器。原检查参数为：

- `required_movement_radius`：0.5 m
- `movement_time_allowance`：10 s

控制器每隔约 10 秒就会因为小车没有取得足够的移动进展而中断路径跟踪，但这个时间小车还没有转向好，所以将允许移动时间临时调整至 60 s，为机器人提供更充足的转向和路径跟踪时间。


##### 2.正常变化

调整参数后，机器人重新规划了绕开障碍物的路线，并成功绕过新增障碍物，完成动态避障。

![动态避障成功](images/A2_success.png)

这张图片是成功到达重新规划后的终点的图，添加障碍物后的图片已在上面展示。

## B. Costmap 膨胀半径对照实验

### 0.35 m

![0.35m膨胀半径实验](./images/B1_inflation_035.png)

### 0.85 m

![0.85m膨胀半径实验](./images/B2_inflation_085.png)

### 对照现象与解释

#### 1.实验数据对比

| 对比项目 | 0.35 m | 0.85 m |
|---|---|---|
| 膨胀影响范围 | 较小 | 较大 |
| 路径形状 | 中段存在轻微弯折 | 中段更加平直 |
| 路径点数量 | 192 | 162 |
| 路径总长度 | 4.8569 m | 4.0941 m |
| 绕行系数 | 1.3848 | 1.1673 |
| 规划结果 | 成功 | 成功 |

#### 2.问题回答
膨胀半径从 0.35 m 增大到 0.85 m 后，障碍物周围的代价区域明显扩大，规划路径更加平直，路径长度由 4.8569 m 缩短至 4.0941 m。当环境较为空旷、原路径距离障碍物足够远时，增大膨胀半径后路径几乎不变；当原路径靠近障碍物或经过狭窄通道时，增大的障碍物代价可能促使规划器选择明显外绕的路径。

## C. 关键节点与接口状态验证

### 接口与 Lifecycle 状态截图

![接口及Lifecycle状态](images/C_interfaces.png)

### 简答
1.   - BT Navigator 是靠 /plan 话题还是靠 Action 把路径传给 Controller 的？/plan 起什么作用？

BT Navigator靠 Action 把路径传给 Controller 的。先用ComputePathToPose Action，让Planner Server规划出路线，然后用FollowPath Action把路线发送给Controller Server，最后用Controller计算速度，并控制机器人按照路线前进。

`/plan` 的作用是发布路线，令其在RViz形成可视化，并供给操作人员调试。

### 简答
2.   - 为什么 ros2 node list 能看到节点，还要确认它的 Lifecycle 状态是 active？

`ros2 node list` 能看到节点，说明节点存在，但不说明节点已经进入工作状态。

BT Navigator和Velocity Smoother节点在初始位置设置完成之前就已经存在，但在完成之前Lifecycle的状态仍为 inactive，导航系统还没进入工作状态，需要全部返回active [3]才能说明进入。

## D. 故障排查与 RM 实车仓库初探

### 故障排查思路

**- 全局路径画出来了，但机器人原地不动。**

在实验过程中，机器人曾出现能够生成全局路径，
但无法正常执行路径跟踪的情况。

控制器日志中出现以下错误：

    Transform data too old when converting from map to odom

说明控制器进行坐标变换时，所使用的 TF 数据过旧，
无法满足当前时刻的坐标变换需求。

#### 1. 检查仿真状态、传感器及里程计数据

    ros2 topic hz /clock
    ros2 topic info /odom
    ros2 topic info /scan
    ros2 topic hz /scan

首先检查 Gazebo 是否处于暂停状态，
再检查仿真时钟、里程计和激光雷达是否正常发布数据，
排除仿真停止及传感器数据缺失的问题。

#### 2. 检查 TF 坐标变换

    ros2 run tf2_ros tf2_echo map odom --ros-args -p use_sim_time:=true

    ros2 run tf2_ros tf2_echo odom base_link --ros-args -p use_sim_time:=true

Nav2 导航依赖完整的 TF 坐标变换关系：

    map → odom → base_link → 激光雷达坐标系

其中：

- map：全局地图坐标系。
- odom：里程计坐标系。
- base_link：机器人本体坐标系。
- AMCL：负责定位并提供 map 到 odom 的坐标变换。

如果 TF 缺失或时间戳过旧，控制器便可能无法将
全局规划路径转换到局部控制所需的坐标系。

#### 3. 检查仿真时间同步

    ros2 topic hz /clock
    ros2 param get /amcl use_sim_time
    ros2 param get /controller_server use_sim_time
    ros2 param get /planner_server use_sim_time
    ros2 param get /bt_navigator use_sim_time
    ros2 param get /rviz use_sim_time

Gazebo 仿真环境中的相关节点应统一使用仿真时间，
避免系统时间与仿真时间混用导致坐标变换异常。

#### 4. 检查 Lifecycle 与 Action 状态

    ros2 lifecycle get /planner_server
    ros2 lifecycle get /controller_server
    ros2 lifecycle get /bt_navigator
    ros2 action info /navigate_to_pose
    ros2 action info /follow_path

确认关键导航节点处于 active 状态，
并确认导航及路径跟踪 Action Server 正常存在。

#### 5. 检查局部代价地图与速度指令

在 RViz 中观察 Local Costmap、LaserScan、
机器人轮廓和全局规划路径，
判断机器人周围是否存在障碍物以及可通行空间。

    ros2 topic echo /cmd_vel
    ros2 topic echo /odom --field twist.twist

如果没有有效速度指令，应重点排查控制器、
TF 坐标变换和局部代价地图。

如果存在非零速度指令，但实际运动速度接近零，
则应检查底盘驱动、物理碰撞及仿真运行状态。


### Nav2 配置路径与插件对照

北极熊战队 RM 哨兵实车 Nav2 参数配置文件路径：

    pb2025_nav_bringup/config/reality/nav2_params.yaml

Planner 插件：

    nav2_theta_star_planner/ThetaStarPlanner

Controller 插件：

    pb_omni_pid_pursuit_controller::OmniPidPursuitController

本课默认 Nav2 参数配置文件路径：

    /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml

通过读取本地 YAML 文件，确认默认插件配置。

| 对比项目 | 本课默认配置 | RM 哨兵配置 |
|---|---|---|
| Planner | NavfnPlanner | ThetaStarPlanner |
| Controller | DWBLocalPlanner | OmniPidPursuitController |
| 底盘类型 | 差速底盘 | 全向底盘 |

本课使用 NavfnPlanner 进行全局路径规划，
且 use_astar 为 false，即采用 Dijkstra 算法；
使用 DWBLocalPlanner 评价候选运动轨迹并生成速度指令。

北极熊战队使用 ThetaStarPlanner 进行任意角度路径规划，
减少不必要的路径折线，并采用自主开发的
OmniPidPursuitController，通过前瞻点与 PID 控制
进行路径跟踪，以适应 RM 哨兵全向底盘的运动特点。

## 选做：自动巡逻节点

### 1. 节点实现

使用 Python 编写自动巡逻节点，通过 rclpy 创建
NavigateToPose Action Client，向 /navigate_to_pose
依次发送导航目标。

程序从 YAML 文件读取巡逻点名称、坐标及目标朝向，
按照配置文件中的顺序进行巡逻。

每次发送目标后，等待当前目标的最终 Action Result，
根据返回状态判断是否继续执行下一任务。

源码：[patrol.py](patrol_node/patrol.py)

运行说明：[巡逻节点 README](patrol_node/README.md)

### 2. 巡逻点位配置

| 点位 | X/m | Y/m | yaw/rad |
|---|---:|---:|---:|
| A | 1.101344 | 1.948600 | 0.0 |
| B | -1.814702 | 0.109479 | 0.0 |
| C | -0.031294 | -1.735915 | 0.0 |
| D | 1.702065 | -0.065689 | 0.0 |
| F | 2.321580 | 3.287283 | 0.0 |

三组实验使用同一个 Python 巡逻节点，
仅通过 config_file 参数选择不同的 YAML 配置。

### 3. 实验结果

| 实验 | 巡逻顺序 | 实际结果 | 日志记录耗时 |
|---|---|---|---:|
| 正常巡逻 | A → B → C | 全部成功，3/3 | 56.69 s |
| 修改点位 | C → A → D → B | 全部成功，4/4 | 57.89 s |
| 不可达点 | A → F → C | A 成功，F 失败，C 未执行 | 39.33 s |

耗时根据巡逻程序日志的首末时间戳计算，
包含节点等待 Action Server 等时间。

#### 正常巡逻

机器人依次完成 A、B、C 三个目标点的导航，
每个目标均返回 SUCCEEDED。

最终输出：

```text
全部巡逻成功: 3/3
```

#### 修改点位

不修改 Python 源码，仅更换 YAML 配置文件，
将巡逻顺序修改为 C → A → D → B，并增加 D 点。

四个目标均返回 SUCCEEDED。

最终输出：

```text
全部巡逻成功: 4/4
```

### 失败处理策略

本节点采用遇到失败立即终止巡逻的策略。

程序根据 NavigateToPose Action 返回的最终状态判断
导航是否成功，目标被接受并不代表机器人已经到达。

当返回 ABORTED、CANCELED 或目标被拒绝时，
程序输出当前失败点位及已完成任务数量，
停止后续巡逻，不进行无限重试。

在失败处理实验中，设置 F 点作为不可达目标。

机器人成功到达 A 点后，向 F 点发送导航请求。
虽然请求被 Action Server 接受，但最终返回 ABORTED。

实际日志如下：

```text
[成功/SUCCEEDED] 已到达 A
[失败/ABORTED] F
巡逻中止，失败或取消点位: F
成功到达 1/3 个点位
后续点位不再执行，巡逻未全部成功
```

C 点未被执行，程序正确完成失败处理，
没有将失败任务误判为成功。

### 4. 实验中遇到的问题

在前两次正常巡逻实验中，机器人到达 A 点后，
B 点导航失败，控制器反复出现以下报错：

```text
Resulting plan has 0 poses in it.
Received plan with zero length
Controller patience exceeded
```

检查发现所有相关节点均使用仿真时间，
外部 TF 坐标变换能够正常更新。

通过 ComputePathToPose Action 进行对照实验：

| 检查项目 | 坐标 |
|---|---|
| 机器人 TF 位置 | (0.691, 1.443) |
| 自动获取的规划起点 | (1.500, -0.650) |
| 手动指定后的规划起点 | (0.700, 1.450) |

自动规划起点与机器人当前位置存在约 2.24 m 的偏差。

重新启动 Gazebo 与 Nav2，并完成初始定位后，
机器人当前位置与自动规划起点的偏差减小至约 0.019 m。

在不修改巡逻节点源码和点位配置的情况下，
重新执行巡逻实验，三组实验均得到预期结果。

本次实验确认了规划起点异常现象，并通过重启环境
恢复导航功能，但尚未确定内部位姿异常的根本原因。

### 验收录屏

- 正常巡逻：[patrol_normal.mp4](videos/patrol_normal.mp4)
- 修改点位：[patrol_modified.mp4](videos/patrol_modified.mp4)
- 失败处理：[patrol_failure.mp4](videos/patrol_failure.mp4)

### 实验日志

- [正常巡逻成功日志](evidence/patrol_normal_success.log)
- [修改配置巡逻日志](evidence/patrol_modified.log)
- [不可达点失败处理日志](evidence/patrol_failure.log)
