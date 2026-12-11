# Nav2 仿真排障记录

## 故障原因

2026-12-05 的旧启动日志 `~/.ros/log/2026-12-05-22-16-04-900950-ubuntu-5439/launch.log` 中，`spawn_entity.py` 启动约 0.28 秒后以状态码 1 退出。这是该日志记录的首个错误。旧日志没有保存 Python traceback。

2026-12-06 在 `rm_ros2` 中重新执行同一启动入口，复现了同样的退出。完整终端日志显示，`spawn_entity.py` 的 `#!/usr/bin/env python3` 选中了 `~/miniforge3/envs/rm_ros2/bin/python3`，随后在第 31 行导入 `lxml.etree` 时抛出 `ModuleNotFoundError: No module named 'lxml'`。系统 Python 能从 `/usr/lib/python3/dist-packages/lxml` 导入该模块。

Gazebo 已经加载服务端插件，发布了 `/clock`，也提供了 `/spawn_entity`。生成进程在发出服务请求前退出，因此 Waffle 模型的差速驱动和雷达插件没有实例化。缺失的 `/odom` 和 `odom → base_footprint` 让 Local Costmap 一直等待 TF，Controller 的激活卡在此处，后续导航节点未完成激活。对 init、factory、diff-drive 和 ray-sensor 插件执行 `ldd`，没有发现缺失的动态库或解析到 Miniforge 的库。

## 检查与修复

1. 用 `ps -eo pid,ppid,comm` 检查宿主上的进程，开始测试前没有发现残留的 Gazebo、RViz 或 Nav2 进程。检查 `PATH`、`PYTHONPATH`、`LD_LIBRARY_PATH` 及 ROS、Gazebo 变量，并在激活 Conda 后重新运行 `type -P python3 gzserver ros2`。
2. 检查已安装的 `tb3_simulation_launch.py` 和它使用的 `worlds/world_only.model`、`worlds/waffle.model`。确认本地存在 `ground_plane`、`sun`、`turtlebot3_world` 及 `turtlebot3_common` 网格。Waffle SDF 通过 `libgazebo_ros_diff_drive.so` 发布里程计和 odom TF，通过 `libgazebo_ros_ray_sensor.so` 发布 `/scan`。
3. 新增 [start_nav2.sh](./start_nav2.sh)。它在子进程内重置影响 Python、动态库及 ROS overlay 的路径，加载系统 Humble，再设置本地模型和插件路径并禁用 Gazebo 在线模型库。启动参数直接传给官方 launch。脚本从已激活的 `rm_ros2` 中执行通过，无需安装 Conda 包。

生成脚本的最小复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/miniforge3/etc/profile.d/conda.sh
conda activate rm_ros2
type -P python3 gzserver ros2
head -n 1 /opt/ros/humble/lib/gazebo_ros/spawn_entity.py
/opt/ros/humble/lib/gazebo_ros/spawn_entity.py -h
/usr/bin/python3 -c 'import sys, lxml; print(sys.executable, lxml.__file__)'
ldd /opt/ros/humble/lib/libgazebo_ros_factory.so
```

两组启动使用同一 Humble launch 和默认 Waffle SDF，均关闭 GUI。验证使用 `ROS_DOMAIN_ID=83`、`ROS_LOCALHOST_ONLY=1` 和 `GAZEBO_MASTER_URI=http://127.0.0.1:11383` 隔离测试。

| 检查项 | 激活 `rm_ros2` 后直接启动 | 从同一环境运行 `start_nav2.sh` |
| --- | --- | --- |
| `/spawn_entity` | 服务存在，客户端导入失败 | 服务可用且返回成功 |
| Waffle 模型 | 生成进程以状态码 1 退出 | `Successfully spawned entity [turtlebot3_waffle]` |
| `/clock`、`/odom`、`/scan` 发布者数 | 1、0、0 | 1、1、1，均实际收到消息 |
| 雷达 | 无消息 | `base_scan`，每帧 360 束 |
| TF | Local Costmap 持续报 `odom` 不存在 | 验证了 `map → odom → base_footprint → base_link → base_scan`，也能直接查询 `map → base_link` |
| Lifecycle | Controller 等待 Local Costmap 的 TF | AMCL、Map Server、Controller Server、Smoother Server、Planner Server、Behavior Server、BT Navigator、Waypoint Follower、Velocity Smoother 均为 `active [3]` |

## 实际导航验收

使用系统 Python 的 ROS 2 客户端发布 `/initialpose`，按默认生成位置初始化 AMCL（`map` 坐标 `(-2.00, -0.50)`，航向 0），等待 TF 和 Lifecycle 就绪后通过 `/navigate_to_pose` 发送目标 `(-1.25, -0.50)`，航向 0。结果如下。

- Action 接受目标，结果为 `STATUS_SUCCEEDED (4)`。Nav2 日志记录 `Goal succeeded`。
- 客户端收到 236 条 Action 反馈、3 条 `/plan` 和 46 条 `/cmd_vel` 消息。
- 里程计从 `(-2.000, -0.500)` 变为 `(-1.493, -0.499)`，实际移动 0.507 m。
- 最终 TF 的地图位置为 `(-1.498, -0.510)`，距目标 0.248 m，在默认 0.25 m 位置容差内。
- `gz model -m turtlebot3_waffle -i` 独立查到实体 ID 72，Gazebo 世界坐标为 `(-1.483, -0.499)`。
- 发布初始位姿时 AMCL 曾记录一次约 2 ms 的时间外推警告，之后成功发布 `map → odom` 并完成导航。

当次原始终端日志位于 `/tmp/nav2-acceptance.lSJTUE/`，包括 `conda.log`、`conda-graph.log`、`system.log` 、`verification.log` 和 `system-model-info.log`。实验通过终端 Action 客户端完成，本次没有采集作业所需的 RViz 截图。

## 启动与复查命令

打开 Gazebo 和 RViz：

```bash
./start_nav2.sh headless:=False
```

无界面复查：

```bash
./start_nav2.sh headless:=True use_rviz:=False
```

在使用系统 Humble 的另一终端中执行以下命令。若启动终端设置了 `ROS_DOMAIN_ID` 或 `ROS_LOCALHOST_ONLY`，检查终端应使用相同值。

```bash
source /opt/ros/humble/setup.bash
ros2 service type /spawn_entity
ros2 topic info /odom --verbose
ros2 topic info /scan --verbose
ros2 topic echo /scan --once --field header
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 action info /navigate_to_pose
```

在默认生成位置用 RViz 的 **2D Pose Estimate** 初始化 AMCL，或者发布下面的初始位姿。等待 `ros2 run tf2_ros tf2_echo map base_link` 给出变换后，按 Ctrl+C 退出查询，再发送测试目标。

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}, covariance: [0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03]}}'
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: -1.25, y: -0.50}, orientation: {w: 1.0}}}}' --feedback
```
