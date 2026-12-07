# 2. 构建工作空间

> **本章目标**：用一条 colcon 命令把 `src/` 下所有 ROS 2 包编译出来。
> **前提**：完成 [1-installation.md](1-installation.md) 的全部验证项。

## 2.1 先看一眼你的工作空间

【本机】

```bash
cd ~/Develop/planner_ws
ls src
```

预期输出：

```
go2_bridge  gtsam  Livox-SDK2  livox_ros_driver2  SCAN-Planner  setup.md  simulate  voxel-slam-ros2
```

会被 colcon 构建的是其中的 ROS 2 包（约 20 个），包括：

- **SCAN-Planner 系**：`scan_planner`（规划主节点）、`plan_env`、`path_searching`、`bspline_opt`、`traj_utils`、`scan_planner_msgs`，以及仿真器包 `map_generator`、`mockamap`、`local_sensing_node`、`go2_description`、`odom_visualization`、`pose_utils`、`waypoint_generator`；
- **go2_bridge**：真机桥接（含内嵌 unitree_sdk2）；
- **voxel_slam** + **voxelslam_pointcloud2**：SLAM 与它的 RViz 显示插件；
- **livox_ros_driver2**：雷达驱动。

不会被构建的：`gtsam`（已系统级安装，见下）、`Livox-SDK2`（已系统级安装）、`simulate`（纯 Python 占位工程，不是 ROS 包）、`setup.md`（空文件）。

## 2.2 安装 ROS 依赖清单

【本机】

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

这一步读取各包 `package.xml` 声明的依赖并自动 `apt install`。`-r` 表示遇到个别失败继续，最后看输出结尾有没有报错即可，个别包（如 unitree_sdk2 相关）不在 rosdep 数据库里属正常。

## 2.3 一键构建

【本机】

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip gtsam \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
```

三个参数的作用，逐个解释：

| 参数 | 为什么需要 |
|---|---|
| `--symlink-install` | Python 脚本/launch/配置文件改动后**无需重新编译**，对新手调试非常友好 |
| `--packages-skip gtsam` | `src/gtsam` 虽带 `package.xml`，但我们已经在第 1 章系统级安装了 4.3.0，跳过避免重复构建（编译要十几分钟） |
| `-DCMAKE_BUILD_TYPE=Release` | 不开 Release 优化，规划器实时性不够，机器狗会走得卡顿 |
| `-DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy` | livox_ros_driver2 的开关：ROS 2 版本 + Jazzy 的消息 typesupport 链接方式 |

预期输出（结尾）：

```
Finished <<< waypoint_generator
Finished <<< scan_planner
...
Summary: 20 packages finished [Xmin Ys]
```

> ⏱️ 全量编译大约 5–15 分钟（看 CPU）。编译期间报红不一定失败，看最后 `Summary:` 行。

**验证**：

```bash
source ~/Develop/planner_ws/install/setup.bash
ros2 pkg list | grep -E "scan_planner|voxel_slam|go2_bridge|livox_ros_driver2"
```

预期输出（至少包含）：

```
go2_bridge
livox_ros_driver2
scan_planner
scan_planner_msgs
voxel_slam
```

再验证 launch 文件能正常加载：

```bash
ros2 launch scan_planner run.launch.py --show-args
```

✅ 预期输出是一串参数（`is_real_world`、`navi_mode`、`sensor_type` …），**本机已实测通过**。看到这个输出，构建就算彻底成功了。

## 2.4 关于 GPU 后端（可选，新手可跳过）

SCAN-Planner 的仿真传感器渲染有两个后端：

- **CPU 后端**（`pcl_render_node`，默认）：无需额外配置；
- **GPU 后端**（`opengl_render_node`）：需要 1.1 节的 OpenGL 相关库，且**编译期 + 运行期要配套**：

```bash
# 编译期开启（此时才会有 opengl_render_node 这个可执行文件）
colcon build --symlink-install --packages-up-to local_sensing_node \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_GPU=ON

# 运行期配套指定
ros2 launch scan_planner run.launch.py ... use_gpu:=true
```

> ⚠️ 常见坑：编译时没开 `-DUSE_GPU=ON` 却运行 `use_gpu:=true`，launch 找不到 `opengl_render_node` 会直接失败。两处必须一致。新手建议全程 `use_gpu:=false`。

## 2.5 常见构建报错

| 报错关键字 | 原因与解法 |
|---|---|
| `Could not find a package configuration file provided by "GTSAM"` | 第 1 章 GTSAM 没装好。`ls /usr/local/lib/cmake/GTSAM` 确认；若装在别处，用 `-DCMAKE_PREFIX_PATH=/你的安装前缀` |
| `Could NOT find Armadillo` | `sudo apt install libarmadillo-dev` |
| `liblivox_lidar_sdk_shared.so ... not found` | 第 1.2 步没做或没 `sudo make install`。装完记得 `sudo ldconfig` |
| `Failed <<< cv_bridge` 或头文件找不到 | 确认 apt 装了 `ros-jazzy-cv-bridge`；Humble/Jazzy 混用机器时见 [7-faq.md](7-faq.md) |
| `Package 'xxx' not found`（rosdep） | 多半是该依赖本就不在 rosdep 数据库，跳过即可，看最终编译是否成功 |
| 某个包单独失败想重编 | `colcon build --packages-select 失败的包名 --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy` |

> 💡 小技巧：只想编译规划器相关的包时，用 `--packages-up-to scan_planner` 会连它依赖的包一起编，比全量快很多。

下一章：[3-simulation.md](3-simulation.md) — 纯仿真跑通规划器（新手第一课）。
