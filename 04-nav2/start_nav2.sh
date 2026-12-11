#!/bin/bash
set -eo pipefail

# Keep the apt-installed ROS and Gazebo stack independent of Conda and ROS overlays.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH
unset LD_LIBRARY_PATH LD_PRELOAD PYTHONPATH PYTHONHOME PYTHONUSERBASE
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION GAZEBO_RESOURCE_PATH
unset GAZEBO_PLUGIN_PATH
export PATH=/usr/bin:/bin
export PYTHONNOUSERSITE=1

ros_setup=/opt/ros/humble/setup.bash
if [[ ! -r "$ros_setup" ]]; then
    printf '找不到 ROS 2 Humble 环境 %s\n' "$ros_setup" >&2
    exit 1
fi
source "$ros_setup"

export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/opt/ros/humble/share/turtlebot3_gazebo/models
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:/usr/lib/x86_64-linux-gnu/gazebo-11/plugins
export GAZEBO_MODEL_DATABASE_URI=""

exec ros2 launch nav2_bringup tb3_simulation_launch.py "$@"
