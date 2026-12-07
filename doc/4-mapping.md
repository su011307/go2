# 4. 用 VoxelSLAM 建点云地图

> **本章目标**：用激光雷达数据跑 VoxelSLAM 建出一张点云地图（PCD），再喂给 SCAN-Planner 用（就是第 3 章的 `use_pcd_map:=true`）。
> **前提**：完成 [1-installation.md](1-installation.md)、[2-build.md](2-build.md)。
> **两种数据来源**：回放示例 rosbag（没硬件也能做），或录制自己的雷达数据（需要真机/雷达）。

## 4.1 VoxelSLAM 是什么

VoxelSLAM 是港大 MARS 实验室 [Voxel-SLAM](https://github.com/hku-mars/Voxel-SLAM) 的 ROS 2 移植（本工作空间用 `turtiesio/voxel-slam-ros2`）。它做**激光惯性 SLAM**：吃雷达点云 + IMU，输出机器狗位姿和点云地图。它在本系统中的角色：

```mermaid
graph LR
    L[雷达 + IMU<br/>/livox/lidar /livox/imu] --> V[VoxelSLAM]
    V -->|位姿| P[SCAN-Planner<br/>实时定位输入之一]
    V -->|点云地图 PCD| M[SCAN-Planner<br/>use_pcd_map:=true]
```

> 📌 与规划器的关系要说清楚：SCAN-Planner **不强依赖** VoxelSLAM。仿真时地图是程序生成的；真机时实时定位也可以用别的 LIO（真机链路目前接的是 VoxelSLAM，见第 6 章）。VoxelSLAM 最确定的用途是**建地图**。

## 4.2 跑通 bag 回放建图

### 第 1 步：准备数据

**选项 A：示例 rosbag**。上游 Voxel-SLAM 项目主页（[hku-mars/Voxel-SLAM](https://github.com/hku-mars/Voxel-SLAM) README）提供若干示例数据集下载（如 `compus_elevator`），下载后解压到任意目录。

**选项 B：录自己的**（有一台 Livox 雷达 + 按 [5-connection.md](5-connection.md) 配好网络后）：

```bash
# 先启动雷达驱动（MID360 为例）
ros2 launch livox_ros_driver2 msg_MID360_launch.py
# 另一个终端录制（CustomMsg 格式，两个话题都要）
ros2 bag record /livox/lidar /livox/imu -o my_run
```

> ⚠️ 用 `msg_*` launch（CustomMsg 格式）录制的 bag，回放时机器上必须装有 `livox_ros_driver2`（消息类型定义在里面），否则 `ros2 bag play` 报找不到消息类型——同一工作空间构建过就没事。

### 第 2 步：启动 VoxelSLAM

【本机】终端 A，雷达是 MID360 就用 `mid360` 配置：

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch voxel_slam vxlm_mid360.launch.py
```

其他雷达对应 launch：`vxlm_avia` / `vxlm_hesai` / `vxlm_ouster` / `vxlm_velodyne` / `vxlm_gazebo`（配 SCAN-Planner 仿真器的点云）。配置文件在 `src/voxel-slam-ros2/VoxelSLAM/config/`，里面定义了输入话题（默认 `/livox/lidar`、`/livox/imu`）、雷达类型、体素尺寸、IMU 噪声等。

### 第 3 步：回放数据

【本机】终端 B：

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag play 你的bag目录 --start-paused
```

先**按空格开始播放**。预期：RViz（用 `ros2 launch voxel_slam` 配套的 rviz 配置或手动加 `/map_cmap` 等显示）里逐帧长出点云地图，`/map_path` 显示轨迹。

### 第 4 步：触发全局优化并保存

bag 播放完毕（或播完关键段落后）：

```bash
# 终端 C —— 节点名以 ros2 node list 为准（代码里是 voxel_slam，上游 README 写作 /voxelslam）
ros2 node list | grep -i voxel
ros2 param set /voxel_slam finish true
```

全局 BA（光束法平差）完成后，结果写到配置里 `save_path` 指定的目录：

| 文件 | 内容 |
|---|---|
| `0.pcd, 1.pcd, ...` | 逐帧点云（局部坐标系） |
| `alidarState.txt` | 位姿轨迹：时间 + 位置 + 四元数 + 速度 + IMU 偏置 |
| `edge.txt` | 跨回环的约束边 |

## 4.3 导出整张 PCD 地图（给 SCAN-Planner 用）

> ⚠️ 现状如实说明：上游最近一次提交（`4d06f3e`）**移除了「一键合并 PCD」功能**，README 提到的 `pcd_to_map.py` 脚本在本工作空间中并不存在。目前可行的导出方式如下。

**方式 A（推荐）：从 `/map_cmap` 话题导出**。VoxelSLAM 在线维护的全局地图就发布在 `/map_cmap`，用 PCL 官方工具直接落盘：

```bash
sudo apt install ros-jazzy-pcl-ros
source ~/Develop/planner_ws/install/setup.bash

# 订阅 /map_cmap，每来一帧存一个 PCD；地图基本不再变化后 Ctrl+C
ros2 run pcl_ros pointcloud_to_pcd --ros-args \
    -r input:=/map_cmap -p file_prefix:=/tmp/vxlm_map_
ls -lt /tmp/vxlm_map_*.pcd | head    # 取最新（最大）的那张就是完整地图
```

**方式 B：自己写十几行 Python**（`/tmp/save_map.py`）：

```python
#!/usr/bin/env python3
"""订阅 /map_cmap 一次，把点云保存为 ASCII PCD。"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

class SaveMap(Node):
    def __init__(self):
        super().__init__('save_map')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PointCloud2, '/map_cmap', self.cb, qos)

    def cb(self, msg):
        pts = list(pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True))
        with open('/tmp/vxlm_map.pcd', 'w') as f:
            f.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
                    'TYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\n'
                    'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n' % (len(pts), len(pts)))
            for x, y, z in pts:
                f.write('%f %f %f\n' % (x, y, z))
        self.get_logger().info('saved %d points to /tmp/vxlm_map.pcd' % len(pts))
        raise SystemExit(0)

rclpy.init(); rclpy.spin(SaveMap())
```

```bash
python3 /tmp/save_map.py
# 验证：文件头是 PCD 格式、点数 > 0
head -12 /tmp/vxlm_map.pcd
```

> ❓ 方式 B 未实测（方式 A 为标准工具，更稳）。若 `/map_cmap` 是持续发布的（而非 latched），把 QoS 改成默认的 `depth=10` 即可。

## 4.4 把地图喂给 SCAN-Planner

回到第 3 章的启动方式，加上地图参数：

```bash
ros2 launch scan_planner run.launch.py \
    is_real_world:=false navi_mode:=1 sensor_type:=lidar \
    controller_mode:=closed_loop use_gpu:=false \
    use_pcd_map:=true pcd_map_file:=/tmp/vxlm_map.pcd
```

验证：RViz 里能看到你建的场景地图；把 `init_x/init_y/init_z`（机器人初始位置）改到地图中的空旷处，再用 2D Goal 下目标。

> 💡 坐标系提示：VoxelSLAM 的地图以建图起点为原点（`camera_init` 系），而仿真里机器人的初始位置默认在 (-19, 1, 0.3)。地图和初始位姿是两回事——地图只是环境，机器人出生点要用 `init_*` 参数对准地图里的空地。

## 4.5 常见问题

| 现象 | 排查 |
|---|---|
| `ros2 bag play` 报消息类型找不到 | bag 是 CustomMsg 录的，本机没构建 `livox_ros_driver2`——回到第 1.3 节 |
| 回放时地图不长 / 很稀 | 先 `--start-paused` 暂停启动、等 VoxelSLAM 节点完全起来再按空格；检查 `ros2 topic hz /livox/lidar` 是否有数据 |
| `finish` 参数设不了 | `ros2 param list` 看节点实际名字；参数名是 `finish`，值 `true` |
| 建出来的图歪/重影 | IMU 与雷达外参不对。真机配置见 `src/go2_bridge/config/voxel_slam.yaml`（含 MID360 的安装偏置） |

下一章：[5-connection.md](5-connection.md) — 真机网络连接。
