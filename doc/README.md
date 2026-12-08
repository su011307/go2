# Quick Start

> 确保装好了ubuntu2404、ros2 jazzy和ros-dev-tools。[官方安装指南](https://docs.ros.org/en/jazzy/Installation/)

```mermaid
graph TD
    L[点云 + IMU] --> SLAM[VoxelSLAM<br/>定位 + 建图]
    SLAM --> PIB[位姿/点云适配<br/>planning_input_bridge]
    PIB --> PLAN[SCAN-Planner<br/>占据地图 + 轨迹规划]
    RVIZ[RViz 2D Goal] -->|目标点| PLAN
    PLAN --> TC[轨迹跟踪<br/>go2_trajectory_controller]
    TC --> CVB[速度桥<br/>go2_cmd_vel_bridge]
    CVB --> GO2[Go2 机器狗]
    GO2 -.运动.-> L
    SLAM -.->|PCD 地图| PLAN
```

## 安装依赖

安装共 4 步，**顺序不能打乱**：

```mermaid
graph LR
    A[系统依赖] --> B[Livox-SDK2]
    B --> C[livox_ros_driver2]
    C --> D[GTSAM]
```

### 系统依赖

在本机上执行下列安装

```bash
sudo apt update
sudo apt install -y \
    libeigen3-dev \
    libpcl-dev \
    libboost-all-dev \
    libtbb-dev \
    libarmadillo-dev
```

如果需要使用 GPU 渲染，安装：

```bash
sudo apt install -y libglew-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev
```

### Livox-SDK2

需要注意顺序，SDK 必须先于 ROS2 驱动安装

Livox-SDK2 需要安装到 **系统目录 `/usr/local`**，在本机上执行：

```bash
cd /path/to/workspace/src/Livox-SDK2
mkdir -p build && cd build
cmake .. && make -j8  # 取决于电脑配置, 一般用物理核心数或核心数+1, 语法是 -j<线程数>
sudo make install
```

### livox_ros_driver2

这个驱动仓库同时支持 ROS 1 和 ROS 2，需要用官方脚本切换到 ROS 2 的消息定义和 launch 文件。在本机上执行：

```bash
cd /path/to/workspace/src/livox_ros_driver2
./build.sh jazzy
```

### GTSAM

> Voxel-SLAM 理论上锚定的 GTSAM 是 4.2.0, 但是 4.3.0 也能正常工作

gtsam只用安装一次。它编译会花费很长时间，只要第一次编译并`sudo make install`之后就不需要再编译了。使用colcon的时候添加`--packages-skip gtsam`可以节省几十分钟的时间

```bash
cd /path/to/workspace/src/gtsam
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install
```

编译完成后执行命令，应该会看到下面输出

```bash
ls -l /usr/local/lib/libgtsam.so* /usr/local/lib/cmake/GTSAM
```

```
/usr/local/lib/libgtsam.so  
/usr/local/lib/libgtsam.so.4  
/usr/local/lib/libgtsam.so.4.3.0
/usr/local/lib/cmake/GTSAM:
GTSAMConfig.cmake ...
```

## 构建

### ros依赖

在本机上执行：

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 本机

在本机上执行

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip gtsam \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
```

### 机器狗

同一个工作空间需要在两台机器上各有一份，这意味着需要编译两次。机器狗身上使用的是ubuntu2204（ros2 humble），会有细微的差别。在机器狗上执行：

```bash
cd /path/to/workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-skip gtsam --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
source install/setup.bash
```

## 连接

| 网络 | 网段 | 连的是谁 | 用途 |
|---|---|---|---|
| **机器狗内网** | `192.168.123.x/24` | 本机/Jetson ↔ Go2 本体 | 运动控制（Unitree SDK） |
| **雷达网** | `192.168.1.x/24` | Jetson ↔ Livox MID360 | 点云 + IMU 数据 |

```mermaid
graph LR
    PC[本机<br/>192.168.123.51] ---|USB 网卡| DOG[Go2 本体<br/>192.168.123.161]
    JET[Jetson<br/>192.168.123.18 + 192.168.1.50] ---|机内网络| DOG
    JET ---|以太网| LIDAR[Livox MID360<br/>192.168.1.161]
```

### 启动机器狗

1. 用网线把机器狗的网口和电脑的网卡连起来
2. 给 Go2 充满电、开机

### 配置本机网卡（连机器狗内网）

【本机】先找到你的网卡名：

```bash
nmcli dev | grep ethernet
```

预期输出（网卡名因机器而异）：

```
enx842141f2710c  ethernet  不可用  --
```

记住 `enx` 开头（或 `enp`/`eth`）的那串名字，然后新建连接：

```bash
sudo nmcli con add \
    ifname enx842141f2710c \
    con-name Go2 \
    type ethernet \
    ipv4.address 192.168.123.51/24 \
    ipv4.method manual
```

### 配置机器狗网卡

机载的网口同时承载机器狗内网地址和雷达网地址。在机器狗上执行：

```bash
ip -4 address show dev enP8p1s0

sudo nmcli con mod "Wired connection 1" +ipv4.addresses 192.168.1.50/24
sudo nmcli con up "Wired connection 1"

ip -4 address show dev enP8p1s0
# 验证雷达
ping -c 3 192.168.1.161
```

预期输出：`ip -4 address show` 同时列出 `192.168.123.18/24` 和 `192.168.1.50/24`；ping 通 `192.168.1.161`。

### 检查/修改雷达配置文件

雷达驱动的网络参数在 src/livox_driver_ros2下的config json配置里

```json
"host": {
    "cmd_data_ip": "192.168.1.50",
    "push_msg_ip": "192.168.1.50",
    "point_data_ip": "192.168.1.50",
    "imu_data_ip": "192.168.1.50",
    ...
},
"lidar": [
    {
        "ip": "192.168.1.161",
        ...
    }
]
```

- `host` 的四个 IP = 机器狗网卡的雷达网地址
- `lidar.ip` = 雷达ip（`192.168.1.1xx`，见设备标签后两位）

在机器狗上执行：

```bash
source /opt/ros/humble/setup.bash
source /path/to/workspace/planner_ws/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

另一个终端：

```bash
ros2 topic hz /livox/lidar  # 10hz
ros2 topic hz /livox/imu  # 200hz
```

## 启动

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

> 注意`local_viewer.py`的第二个参数是本机工作空间路径,它要在本机重新发布话题

### 4. 本机键盘遥控

在本地再开一个终端：

```bash
cd /path/to/workspace/planner_ws
bash src/go2_bridge/scripts/run_keyboard_ssh.bash <user>@<ip> /path/to/workspace/on/local/planner_ws
```

## 实机

退出 Jetson 终端 2 的执行器（Ctrl+C），换 live 模式重启。在机器狗上执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_execution.launch.py \
    dry_run:=false network_interface:=enP8p1s0
```

> `network_interface`填机器狗内网的网卡名
