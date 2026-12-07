# 附录 A. 参考表

## A.1 一句话命令速查

```bash
# ===== 【本机】仿真 =====
ros2 launch scan_planner run.launch.py is_real_world:=false navi_mode:=1 sensor_type:=lidar controller_mode:=closed_loop use_gpu:=false
ros2 launch scan_planner rviz.launch.py
ros2 run scan_planner keypoint_recorder.py --output keypoints.yaml

# ===== 【Jetson】真机 =====
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_real.launch.py livox_config:=$HOME/planner_ws/src/livox_ros_driver2/config/MID360_config.json
ros2 launch go2_bridge go2_execution.launch.py                       # dry-run
ros2 launch go2_bridge go2_execution.launch.py dry_run:=false network_interface:=enP8p1s0   # ⚠️ 实机

# ===== 【本机】真机监控 =====
ros2 run go2_bridge local_viewer.py 用户名@Jetson ~/Develop/planner_ws
bash src/go2_bridge/scripts/run_keyboard_ssh.bash 用户名@Jetson ~/Develop/planner_ws

# ===== 建图 =====
ros2 launch voxel_slam vxlm_mid360.launch.py
ros2 bag play <bag目录> --start-paused
ros2 param set /voxel_slam finish true

# ===== 常用诊断 =====
ros2 topic hz /livox/lidar          # 雷达 ~10 Hz
ros2 topic hz /go2/validated/imu    # 过滤后 IMU ~200 Hz
ros2 topic echo /go2/input_status --once
ros2 topic echo /execution/status --once
```

## A.2 关键节点一览

| 节点 | 所在包 | 干什么 |
|---|---|---|
| `scan_planner_node` | scan_planner | 规划主节点：FSM + 路径搜索 + B 样条优化 |
| `closed_loop_controller`（真机里是 `go2_trajectory_controller`） | plan_manage / go2_bridge | 轨迹跟踪，输出 `cmd_vel` |
| `open_loop_controller` | plan_manage | 轨迹按时间回放（调试用） |
| `go2_kinematic_sim` / `go2_gait_publisher` | plan_manage | 仿真运动学模型 / 关节可视化 |
| `map_pub` | map_generator | 加载 PCD 发布全局地图 |
| `mockamap_node` | mockamap | 程序化生成随机地图 |
| `pcl_render_node` / `opengl_render_node` | local_sensing_node | CPU / GPU 虚拟传感器 |
| `voxel_slam` | voxel_slam | 激光惯性 SLAM |
| `livox_lidar_publisher` | livox_ros_driver2 | MID360 驱动 |
| `sensor_input_bridge_node` | go2_bridge | 点云/IMU 校验过滤（C++ 高频） |
| `planning_input_bridge.py` | go2_bridge | SLAM 输出 → 规划器输入适配 |
| `tf_odom_bridge_node` | go2_bridge | TF ↔ Odometry 桥接 |
| `go2_cmd_vel_bridge_node` | go2_bridge | 速度指令 → Unitree SDK（含 dry-run、锁、钳位） |
| `go2_keyboard.py` | go2_bridge | 键盘遥控 |

## A.3 关键话题

**规划链**

| 话题 | 类型 | 说明 |
|---|---|---|
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | RViz 2D Goal → 规划目标 |
| `/initial_path` | `nav_msgs/Path` | navi_mode=3 的参考路线 |
| `/planning/bspline` | `scan_planner_msgs/Bspline` | 规划输出轨迹 |
| `/planning/go2_execution_frozen` | `std_msgs/Bool` | 冻结执行信号（控制→规划） |
| `/cmd_vel` | `geometry_msgs/Twist` | 速度指令（仿真为 `/quad_0/cmd_vel`） |
| `/body_pose` | `nav_msgs/Odometry` | 车体位姿（真机为 `/LIO/odom_vehicle`） |

**地图与感知**

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar` / `/livox/imu` | `livox_ros_driver2/CustomMsg` / `sensor_msgs/Imu` | 雷达原始数据 |
| `/go2/validated/lidar` / `/go2/validated/imu` | 同上 | 过滤校验后 |
| `/grid_map/occupancy`、`/grid_map/occupancy_inflate`、`/grid_map/unknown` | `sensor_msgs/PointCloud2` | 栅格地图可视化 |
| `/map_cmap`、`/map_pmap`、`/map_scan`、`/map_path` | `sensor_msgs/PointCloud2` | VoxelSLAM 地图/轨迹 |

**真机执行与状态**

| 话题 | 类型 | 说明 |
|---|---|---|
| `/go2/planning/goal` | `geometry_msgs/PoseStamped` | 目标点回传到 Jetson |
| `/go2/planning/cloud` | `sensor_msgs/PointCloud2` | 规划器用的点云 |
| `/go2/input_ready`、`/go2/input_status` | `std_msgs/Bool` / JSON 字符串 | SLAM 就绪状态（READY / WAITING_FOR_SLAM） |
| `/execution/enabled`、`/execution/mode`、`/execution/status`、`/execution/applied_cmd` | — | 执行器状态链 |
| `/execution/manual_command` | `geometry_msgs/TwistStamped` | 键盘手动指令 |
| `/execution/keyboard_alive` | `std_msgs/Bool` | 键盘心跳 |

**服务**（`go2_cmd_vel_bridge_node`，`std_srvs/Trigger`）：`~/resume`、`~/manual`、`~/soft_estop`、`~/reset_soft_estop`、`~/stand_up`、`~/stand_down`、`~/balance_stand`、`~/damp`。

**本机查看器转发的 8 个话题**（SSH 流里只有这些）：`/go2/planning/cloud`、`/grid_map/occupancy`、`/grid_map/occupancy_inflate`、`/optimal_list`、`/goal_point`、`/go2/view/robot_pose`（由 `/LIO/odom_vehicle` 转的箭头）、`/go2/input_status`、`/execution/status`。

## A.4 配置文件速查

| 文件 | 内容 |
|---|---|
| `SCAN-Planner/.../plan_manage/config/planner.yaml` | 栅格地图（分辨率 0.05 m、滑动窗口 10×10×5 m）、膨胀（双圆柱半径 0.25 m、body_height 0.4 m）、占据概率模型、运动学限制（max_vel 0.75、max_acc 0.5）、优化权重 |
| `.../plan_manage/config/controllers.yaml` | 闭环增益与速度上限（max_vx 0.75 / max_vy 0.35 / max_vyaw 1.0）、开环回放、运动学仿真、步态参数 |
| `.../plan_manage/config/simulator.yaml` | mockamap 地图生成参数、虚拟传感器模型（视场、频率、雷达图案）、动态障碍 |
| `.../plan_manage/config/keypoints.example.yaml` | 预设路点模板 |
| `go2_bridge/config/go2_planner.yaml` | 真机规划覆盖参数（max_vel 降到 0.3 等）+ SLAM→规划适配的安装偏置 `imu_to_lidar_*` |
| `go2_bridge/config/go2_execution.yaml` | 执行器：速度上限 0.3/0.2/0.5、`dry_run`、网卡名 |
| `go2_bridge/config/go2_bridge.yaml` | TF/Odometry 桥的坐标系与话题 |
| `go2_bridge/config/voxel_slam.yaml` | 真机 VoxelSLAM 参数（MID360、外参、体素尺寸） |
| `livox_ros_driver2/config/MID360_config.json` | 雷达/主机 IP 与端口（本地已改：192.168.1.161 / 192.168.1.50） |
| `voxel-slam-ros2/VoxelSLAM/config/*.yaml` | 各型号雷达的 SLAM 配置 |

## A.5 run.launch.py 参数表

| 参数 | 默认 | 取值/说明 |
|---|---|---|
| `is_real_world` | false | true=真机（话题切到 `/LIO/*`，不启仿真器） |
| `navi_mode` | 1 | 1=RViz 手动目标；2=预设路点（需 `keypoints_file`）；3=跟随 `/initial_path` |
| `sensor_type` | lidar | `lidar` 或 `depth` |
| `controller_mode` | closed_loop | `open_loop` 或 `closed_loop` |
| `keypoints_file` | '' | navi_mode=2 的路点 YAML |
| `use_gpu` | false | 必须与编译选项 `-DUSE_GPU` 配套 |
| `use_pcd_map` / `pcd_map_file` | false / '' | 用 PCD 地图（绝对路径，文件须存在） |
| `map_size_x/y/z` | 40/40/5 | 程序化地图尺寸 |
| `init_x/init_y/init_z` | -19/1/0.3 | 机器人初始位姿 |
| `use_sim_time` | false | 用仿真时钟 |

## A.6 许可证与第三方组件

| 组件 | 许可证 | 备注 |
|---|---|---|
| SCAN-Planner（主体） | Apache-2.0 | 上游 wuyi2121/SCAN-Planner 的 ROS 2 移植衍生版，`NOTICE` 保留原作者署名（Han Zheng, Zhe Chen, Yiwen Fu, Ming Yang, Tong Qin），原作者不背书本移植 |
| SCAN-Planner 子包 `local_sensing_node`、`mockamap` | GPL-3.0-only | 来自 MARSIM / Mockamap 等项目 |
| SCAN-Planner 子包 `go2_description`、`odom_visualization`、`pose_utils`、`waypoint_generator` | BSD-3-Clause | — |
| go2_bridge | MIT + Apache-2.0（package.xml 声明） | 随包附 `LICENSE-SCAN-Planner`/`NOTICE-SCAN-Planner`（与 SCAN-Planner 的逐字节相同）履行派生代码署名义务 |
| unitree_sdk2（vendored） | BSD-3-Clause | Unitree Robotics；内含 CycloneDDS / iceoryx（Eclipse 许可）等，见 `third_party/unitree_sdk2/licenses/` |
| GTSAM | BSD-3-Clause | borglab/gtsam tag 4.3.0 |
| Voxel-SLAM 移植 / Livox 驱动与 SDK | 见各上游仓库 | 用于研究/开发时请自行核对上游条款 |

> 💡 开源不等于无义务：分发这套系统（哪怕只给合作方）时，Apache-2.0 的 NOTICE、GPL 子包的源码义务、BSD 的署名条款都要带上。上表只是导读，**以各目录内 LICENSE/NOTICE 原文为准**。

## A.7 已知问题与未尽事项

- 仿真 demo、bag 建图流程为「编译已验证、运行按上游文档整理」状态（见 [README.md](README.md) 验证状态表）；
- 真机**目标点回传与实机走行**尚未在验证记录中闭环（2026-12-03 验证时未发目标/运动命令）；
- VoxelSLAM 上游已移除合并 PCD 导出（`4d06f3e`），其提到的 `pcd_to_map.py` 不在本工作空间，导出方案见 [4-mapping.md](4-mapping.md) 4.3；
- `script/setup.bash`、`script/install_system_req.bash` 为未完成草稿（GTSAM 版本与实际不符），以文档命令为准；
- `src/simulate/` 是 MuJoCo 占位工程（无功能）；`Containerfile`、`src/setup.md` 为空文件；
- GridMap 当前使用最近一次位姿回调，**快速移动时需检查地图与实际环境的对齐**（go2_bridge README 验证记录指出）。
