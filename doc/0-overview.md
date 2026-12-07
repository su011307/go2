# 0. 系统总览

> 读完本章你应该能回答：这套系统是干什么的？由哪些部分组成？代码从哪来、能不能用？

## 这套系统做什么

给定一个目标点（在 RViz 地图上点一下），让一台 **Unitree Go2 四足机器狗**在有障碍的环境中自己规划出一条平滑、无碰撞的局部轨迹并走过去。

系统分四级流水线：

1. **感知**：机器狗头部的 **Livox MID360** 激光雷达持续扫描周围环境，输出点云 + IMU 数据；
2. **定位与建图**：**VoxelSLAM**（激光惯性 SLAM）估计机器狗当前位姿，可以先离线建好一张点云地图；
3. **规划**：**SCAN-Planner**（空间碰撞感知局部规划器）在滑动的占据栅格地图上搜索路径，用 B 样条优化出平滑轨迹；
4. **执行**：**go2_bridge** 把轨迹交给轨迹跟踪控制器，转成速度指令，通过 Unitree SDK 发给机器狗。

<div align="center">
  <img src="../src/SCAN-Planner/assets/images/abstract_real.jpg" width="90%"/>
</div>

仿真中可以不接真机，系统自带一套仿真器（程序化地图 / PCD 地图 + 虚拟雷达），规划、控制闭环全部可以在一台电脑上跑通——**这就是新手的第一课（第 3 章）**。

## 硬件清单

| 硬件 | 用途 | 备注 |
|---|---|---|
| Unitree Go2（EDU/其他带 SDK 的型号） | 执行运动 | 通过以太网与 Jetson 通信 |
| Livox MID360 激光雷达 | 感知 | 装在机器狗上，以太网直连 Jetson |
| Jetson（Orin 等，Ubuntu 22.04 + ROS 2 Humble） | 机载计算：雷达驱动 + SLAM + 规划 + 控制 | 也可用其他 Linux 小主机替代 |
| 本机笔记本（Ubuntu 24.04 + ROS 2 Jazzy） | 远程监控：RViz 显示 + 下发目标点 + 键盘遥控 | 就是你现在的电脑 |
| USB 网卡 / 网线 | 连接机器狗内网 | 见第 5 章 |

> 💡 没有真机也可以：只用本机跑第 3、4 章的仿真与建图流程。

## 软件架构

### 单机仿真（第 3 章）

```mermaid
graph LR
    subgraph 仿真器
        MAP[map_generator / mockamap<br/>全局地图] --> REND[pcl_render_node<br/>虚拟雷达]
    end
    REND -->|点云/深度/位姿| GM[plan_env: GridMap<br/>滑动占据地图]
    GM --> FSM[scan_planner_node<br/>规划 FSM + B 样条优化]
    RVIZ[RViz 2D Goal] -->|/move_base_simple/goal| FSM
    FSM -->|/planning/bspline| CTRL[closed_loop_controller]
    CTRL -->|/cmd_vel| SIM[go2_kinematic_sim<br/>运动学仿真]
    SIM -->|/quad_0/body_pose| FSM
```

### 真机双机（第 6 章）

```mermaid
graph TD
    subgraph Jetson["Jetson（ROS_DOMAIN_ID=10, LOCALHOST_ONLY=1）"]
        LIVOX[livox_ros_driver2<br/>MID360 驱动] --> SIB[sensor_input_bridge<br/>点云/IMU 过滤]
        SIB --> SLAM[VoxelSLAM<br/>定位/建图]
        SLAM --> PIB[planning_input_bridge<br/>位姿/点云适配]
        PIB --> PLAN[scan_planner_node]
        PLAN --> TC[go2_trajectory_controller<br/>轨迹跟踪]
        TC --> CVB[go2_cmd_vel_bridge<br/>unitree_sdk2 → Go2]
    end
    subgraph 本机["本机（ROS_DOMAIN_ID=20, LOCALHOST_ONLY=1）"]
        VIEW[local_viewer.py<br/>SSH 流还原] --> RVIZ2[RViz 显示 + 2D Goal]
        KB[go2_keyboard.py<br/>键盘遥控]
    end
    Jetson <-->|"SSH + wire.py 自定义帧协议"| 本机
    RVIZ2 -->|"goal 经 SSH 回传"| PLAN
    KB -->|"手动速度指令"| CVB
```

关键点：**两台机器之间不走 DDS**（各自 `ROS_LOCALHOST_ONLY=1`，domain 也不同），显示数据和目标点全部通过**一条 SSH 连接**上的自定义压缩帧协议传输。这样避免了跨机 DDS 的组播/时钟/防火墙坑，代价是本机看不到 Jetson 上的任意话题，只能看到 `local_viewer.py` 转发的那 8 个话题（清单见 [A-reference.md](A-reference.md)）。

## 代码从哪来（来源与许可证）

工作空间 `src/` 下的每个目录都是独立项目，大多数是上游开源项目的**固定版本检出**：

| 目录 | 是什么 | 来源 | 版本/分支 | 许可证 |
|---|---|---|---|---|
| `src/SCAN-Planner/` | 规划器 + 仿真器（11 个 ROS 2 包） | [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的 `ros2-community` 分支（原作者 Han Zheng 等，论文 arXiv:2606.19555） | 分支检出 | Apache-2.0（个别子包 GPL-3.0/BSD-3，见 [A-reference.md](A-reference.md)） |
| `src/go2_bridge/` | 真机桥接、双机通信、安全执行链 | 本项目维护者编写，含对 SCAN-Planner 派生代码 | — | MIT + Apache-2.0（见附录说明） |
| `src/voxel-slam-ros2/` | VoxelSLAM 激光惯性 SLAM | [turtiesio/voxel-slam-ros2](https://github.com/turtiesio/voxel-slam-ros2)（hku-mars [Voxel-SLAM](https://github.com/hku-mars/Voxel-SLAM) 的 ROS 2 移植） | `main` @ `4d06f3e` | 见上游 |
| `src/livox_ros_driver2/` | Livox 雷达 ROS 2 驱动 | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | `master` @ `2144554` | 见上游 |
| `src/Livox-SDK2/` | Livox 雷达 C SDK | [Livox-SDK/Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | `master` @ `c0796f0` | 见上游 |
| `src/gtsam/` | 因子图优化库（SLAM 依赖） | [borglab/gtsam](https://github.com/borglab/gtsam) | tag `4.3.0` | BSD-3-Clause |
| `src/simulate/` | MuJoCo 仿真器（**占位工程**，暂无功能） | 本项目 | 无提交 | — |

需要注意的几点（诚实起见，都写在这里）：

- SCAN-Planner 是**第三方移植版**，不是原作者官方发布，原作者不为其背书；
- `src/go2_bridge/third_party/unitree_sdk2/` 内嵌了 Unitree 官方 SDK（BSD-3）及其自带的 CycloneDDS/iceoryx，编译时随包构建，不污染系统；
- `livox_ros_driver2/config/MID360_config.json` 在本工作空间被**本地修改过**（雷达 IP `192.168.1.161`、主机 IP `192.168.1.50`，与上游默认值不同），换环境时记得改回来或按第 5 章重新配置；
- `src/gtsam` 是**游离 HEAD**（detached，指向 tag `4.3.0`），不要在其中随手提交代码。

## 术语表

| 术语 | 含义 |
|---|---|
| ROS 2 Jazzy / Humble | 两个 ROS 2 发行版。本机用 Jazzy（Ubuntu 24.04），Jetson 用 Humble（Ubuntu 22.04） |
| colcon | ROS 2 的构建工具，`colcon build` 一次构建工作空间里所有包 |
| PCD | Point Cloud Data，点云地图文件格式（PCL 库的标准格式） |
| B 样条（B-spline） | 一种平滑曲线，规划器用它表示轨迹，天然保证位置/速度连续 |
| 占据栅格地图（GridMap） | 把空间切成小格子，标记「占据/空闲/未知」的地图 |
| 滑动地图 | 只围绕机器人维护固定大小（默认 10×10×5 m）的地图窗口，省算力 |
| CustomMsg | Livox 自定义点云消息（`livox_ros_driver2/msg/CustomMsg`），带逐点时间戳 |
| dry-run | 执行器的「空跑」模式：只发布指令不发给机器狗，默认开启，用于安全验证 |
| 软急停 | 通过软件/SDK 请求停车（键盘空格），比直接断电温和；急停后需显式恢复 |
| DDS / ROS_DOMAIN_ID | ROS 2 通信中间件；不同 domain ID 的节点互相看不见 |
| ROS_LOCALHOST_ONLY=1 | 强制 ROS 2 只在本机回环通信，不走网卡（本系统双机方案的基石） |

下一章：[1-installation.md](1-installation.md) — 安装依赖。
