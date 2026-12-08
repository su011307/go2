# 杂项

## 仿真

没有机器狗也能先把规划器跑通。在本机上执行：

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch scan_planner run.launch.py \
    is_real_world:=false navi_mode:=1 sensor_type:=lidar \
    controller_mode:=closed_loop use_gpu:=false
```

`is_real_world:=false` 表示仿真；`navi_mode` 1 = rviz 点目标，2 = 预设路点，3 = 跟随参考路径。

另一个终端打开 rviz：

```bash
ros2 launch scan_planner rviz.launch.py
```

在 rviz 里选 2D Goal Pose，按住左键拖一下给出目标点和朝向，机器人会规划出轨迹并走过去。不动的话 `ros2 topic hz /quad_0/body_pose`（约 100hz）看看数据是否在流动。

> 可以加载 pcd 地图：`use_pcd_map:=true pcd_map_file:=/path/to/map.pcd`，仓库自带一张 `src/SCAN-Planner/map.pcd`。路径必须是绝对路径。

## 建图

用 VoxelSLAM 建点云地图，给仿真一节的 `use_pcd_map` 用。数据可以用上游（hku-mars/Voxel-SLAM 项目页）提供的示例 rosbag，也可以自己录：

```bash
ros2 bag record /livox/lidar /livox/imu -o my_run  # 需要先启动雷达驱动
```

启动 SLAM，mid360 用下面的 launch，其他雷达换成 vxlm_avia 等：

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch voxel_slam vxlm_mid360.launch.py
```

另一个终端回放，按空格开始播放：

```bash
ros2 bag play <bag目录> --start-paused
```

播完后触发全局优化：

```bash
ros2 param set /voxel_slam finish true  # 节点名以 ros2 node list 为准
```

导出整张地图。订阅 /map_cmap 落盘，地图不再变化后 Ctrl+C，取最新（最大）的那个 pcd：

```bash
sudo apt install ros-jazzy-pcl-ros
ros2 run pcl_ros pointcloud_to_pcd --ros-args -r input:=/map_cmap -p file_prefix:=/tmp/map_
```

> 上游已经删掉了一键合并 pcd 的功能。逐帧 pcd 和轨迹 alidarState.txt 会保存在配置的 save_path 目录下。
> 录 bag 用的是 livox 自定义消息，回放的机器上必须构建过 livox_ros_driver2，否则报找不到消息类型。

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