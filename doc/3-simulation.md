# 3. 仿真上手：让规划器跑起来（新手第一课）

> **本章目标**：不接任何硬件，在一台电脑上跑完整条「地图 → 感知 → 规划 → 控制」链路，然后在 RViz 里点一个目标点，看机器狗（虚拟的）规划并走过去。
> **前提**：完成 [2-build.md](2-build.md)，`ros2 launch scan_planner run.launch.py --show-args` 能正常输出参数。
> **用时**：约 15 分钟。

## 3.1 启动仿真（终端 A）

【本机】打开终端 A：

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch scan_planner run.launch.py \
    is_real_world:=false navi_mode:=1 sensor_type:=lidar \
    controller_mode:=closed_loop use_gpu:=false
```

这行命令里 5 个参数的含义（也是以后真机调试最常用的旋钮）：

| 参数 | 值 | 含义 |
|---|---|---|
| `is_real_world` | `false` | 仿真模式：自动启动仿真器（地图 + 虚拟雷达 + 运动学模型），话题用 `/quad_0/*` |
| `navi_mode` | `1` | 目标点来源：1 = RViz 手动点目标（还有 2 = 预设路点，3 = 跟随参考路径） |
| `sensor_type` | `lidar` | 感知输入类型：`lidar`（点云）或 `depth`（深度相机） |
| `controller_mode` | `closed_loop` | 闭环轨迹跟踪（`open_loop` 则只是按时间回放轨迹，不做跟踪） |
| `use_gpu` | `false` | 用 CPU 渲染虚拟雷达（与编译选项配套，见第 2.4 节） |

预期输出（滚动的日志末尾应有类似）：

```
[scan_planner_node-1] [INFO] [xxxx]: ... planning fsm init ...
[mockamap_node-2] ...
[pcl_render_node-3] ...
```

看到多个节点起来、没有 `process has died` / `RLException` 就是成功。让它继续运行，不要关。

## 3.2 打开 RViz（终端 B）

【本机】再开一个终端 B：

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch scan_planner rviz.launch.py
```

预期：弹出 RViz 窗口，默认配置已加载（Fixed Frame = `world`），应该能看到：

- **点云地图**（灰色/彩色的障碍物点云，仿真器生成的随机地图）；
- **机器人的初始位置**（在 (-19, 1) 附近，由 `init_x/init_y/init_z` 决定）；
- 一些坐标轴和可视化标记。

> 💡 如果 RViz 是空白的：看左上角 Global Options 的 Fixed Frame 是否是 `world`；再看各 Display 是否有黄色警告（话题没数据）。同时确认终端 A 还在正常运行。

## 3.3 下发目标点

1. 点 RViz 顶部工具栏的 **「2D Goal Pose」**（或按快捷键 `G`）；
2. 在地图上**按住鼠标左键拖一下**——拖动方向就是机器人到达后的朝向，松手即发送。

预期现象（30 秒内）：

1. RViz 里出现**红色小球**（目标点）和一条**绿色折线**（A* 搜索的初始路径）、**平滑曲线**（优化后的 B 样条轨迹）；
2. 虚拟机器人沿轨迹移动，滑动地图跟随刷新；
3. 到达目标附近（默认 0.15 m 内）后停下，等待下一个目标。

可以连续多点几个目标，看它重新规划——这就是「局部规划器」的日常。

> 🐛 如果机器人不动：
>
> ```bash
> # 终端 C 检查数据是否在流动
> ros2 topic hz /quad_0/body_pose        # 预期 ~100 Hz（运动学仿真）
> ros2 topic hz /quad_0/cloud            # 预期 ~10 Hz（虚拟雷达）
> ros2 topic echo /planning/bspline --once | head -20   # 下目标后应有轨迹输出
> ```
>
> 都正常但仍不动，多半是目标点落在了障碍物/未知区域里（规划器会拒绝或吸附到附近可行点），换个空旷位置再试。

## 3.4 玩转参数

全部用默认地图玩熟之后，可以试试这些变化（每次改参数就重启终端 A）：

### 换一张 PCD 点云地图

仓库自带一张真实场景地图 `src/SCAN-Planner/map.pcd`（约 48 MB）：

```bash
ros2 launch scan_planner run.launch.py \
    is_real_world:=false navi_mode:=1 sensor_type:=lidar \
    controller_mode:=closed_loop use_gpu:=false \
    use_pcd_map:=true pcd_map_file:=$HOME/Develop/planner_ws/src/SCAN-Planner/map.pcd
```

> 📌 `pcd_map_file` 必须是**绝对路径**且文件存在，否则 launch 直接报错退出。自己建的 PCD 地图怎么来？见 [4-mapping.md](4-mapping.md)。

### 跑预设路点（navi_mode=2）

不用手点目标，让机器人按一串坐标依次走：

```bash
# 终端 B 先录路点（开着仿真时，走到想要的位置按回车记录，Ctrl+C 结束）
ros2 run scan_planner keypoint_recorder.py --output keypoints.yaml

# 终端 A 用录好的路点启动
ros2 launch scan_planner run.launch.py \
    navi_mode:=2 keypoints_file:=$PWD/keypoints.yaml ...
```

也可以手写路点文件（三个数一组 = x, y, z），仓库有模板：`src/SCAN-Planner/src/planner/plan_manage/config/keypoints.example.yaml`。

### 跟随参考路径（navi_mode=3）

订阅 `/initial_path`（`nav_msgs/Path`），适合接全局导航（如 Nav2）输出的路线，规划器负责沿路线做局部避障。

### 更大/更小的地图

```bash
ros2 launch scan_planner run.launch.py ... map_size_x:=80.0 map_size_y:=80.0 map_size_z:=8.0
```

### 开环回放（controller_mode=open_loop）

不跑跟踪控制器，轨迹按时间戳回放位姿。适合只想观察「规划本身」的行为。

## 3.5 本章涉及的话题（想深入时看）

| 话题 | 类型 | 谁发 → 谁收 |
|---|---|---|
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | RViz → 规划器 FSM（目标点） |
| `/planning/bspline` | `scan_planner_msgs/Bspline` | 规划器 → 控制器（平滑轨迹） |
| `/quad_0/cmd_vel` | `geometry_msgs/Twist` | 控制器 → 运动学仿真 |
| `/quad_0/body_pose` | `nav_msgs/Odometry` | 运动学仿真 → 规划器/控制器 |
| `/grid_map/occupancy`、`/grid_map/occupancy_inflate` | `sensor_msgs/PointCloud2` | 栅格地图可视化 |
| `/goal_point`、`/optimal_list` 等 | `visualization_msgs/Marker` | RViz 轨迹可视化 |

完整清单见 [A-reference.md](A-reference.md)。

下一章：[4-mapping.md](4-mapping.md) — 用 VoxelSLAM 建自己的点云地图；如果你急着上真机，可以直接跳到 [5-connection.md](5-connection.md)。
