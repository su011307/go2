# 6. 部署

## 6.1 构建

同一个工作空间需要在两台机器上各有一份，这意味着需要编译两次。机器狗身上使用的是ubuntu2204（ros2 humble），会有细微的差别。在机器狗上执行：

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-skip gtsam --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
source install/setup.bash
```

在本机上执行：

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip gtsam --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
source install/setup.bash
```

## 6.2 启动

### 1. 感知+SLAM+规划

在机器狗上的一个终端执行：

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_real.launch.py livox_config:=/path/to/workspace/src/livox_ros_driver2/config/MID360_config.json  # 如果使用的不是mid360, 在这里换成对应的json
```

在机器狗上的另一个终端执行：

```bash
ros2 topic hz /livox/lidar  # 应该是10hz左右
ros2 topic hz /go2/validated/imu  # 200hz
ros2 topic hz /LIO/odom_vehicle  # 10hz
```

### 2. 执行器

在机器狗上的第三个终端执行：

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_execution.launch.py
```

### 3. 本机rviz查看器

在本机上执行：

```bash
sudo apt-get install -y sshpass
cd /path/to/workspace/planner_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run go2_bridge local_viewer.py <user>@<ip> /path/to/workspace/on/local/planner_ws
```

（`go2` 这样的 SSH 别名可以写进 `~/.ssh/config`；非默认端口用环境变量 `GO2_SSH_PORT` 指定。）

预期：先连 SSH、等远端显示流就绪（15 秒超时），然后**自动弹出 RViz**，能看到点云地图、机器人位置标记。RViz 里的 **2D Goal Pose** 就是给规划器下目标的入口。

> 注意`local_viewer.py`的第二个参数是本机工作空间路径,它要在本机重新发布话题

### 4. 本机键盘遥控

在本地再开一个终端：

```bash
cd /path/to/workspace/planner_ws
bash src/go2_bridge/scripts/run_keyboard_ssh.bash <user>@<ip> /path/to/workspace/on/local/planner_ws
```

## 6.3 实机

退出 Jetson 终端 2 的执行器（Ctrl+C），换 live 模式重启：

【Jetson】

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_execution.launch.py \
    dry_run:=false network_interface:=enP8p1s0
```

> `network_interface`填机器狗内网的网卡名
