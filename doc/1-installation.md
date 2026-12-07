# 1. 安装依赖

> **本章目标**：把规划器和 SLAM 需要的所有第三方依赖装好。
> **起点假设**：你已经有 Ubuntu 24.04 + ROS 2 Jazzy（`ros-jazzy-base` 或桌面版）+ `ros-dev-tools`（colcon、rosdep 等）。如果还没有，先按 [官方安装指南](https://docs.ros.org/en/jazzy/Installation/) 装好再回来。

本章共 4 步，**顺序不能打乱**：

```mermaid
graph LR
    A[系统依赖] --> B[Livox-SDK2]
    B --> C[livox_ros_driver2]
    C --> D[GTSAM]
```

> ⚠️ `src/script/setup.bash`、`script/install_system_req.bash` 是早期草稿（其中 GTSAM 写的 `release/4.2` 与实际使用的 `4.3.0` 不符，脚本末尾也不完整），**不要直接运行**，以本章命令为准。

## 系统依赖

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

下面简单阐释不同包的作用

| 包 | 使用者 |
|---|---|
| `libeigen3-dev` | 几乎所有 C++ 包（矩阵运算） |
| `libpcl-dev` | 点云处理（plan_env、map_generator、voxel_slam 等） |
| `libboost-all-dev`、`libtbb-dev` | local_sensing、GTSAM |
| `libarmadillo-dev` | `pose_utils`、`odom_visualization`（仿真器工具包） |

**如果需要使用 GPU 渲染**，还需要安装：

```bash
sudo apt install -y libglew-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev
```

## 1.2 安装 Livox-SDK2

需要注意顺序，SDK 必须先于 ROS2 驱动安装

Livox-SDK2 需要安装到 **系统目录 `/usr/local`**，在本机上执行：

```bash
cd /path/to/workspace/src/Livox-SDK2
mkdir -p build && cd build
cmake .. && make -j8  # 取决于电脑配置, 一般用物理核心数或核心数+1, 语法是 -j<线程数>
sudo make install
```

然后执行下面的命令，应该能看到四个文件输出

```bash
ls -l /usr/local/lib/liblivox_lidar_sdk_* /usr/local/include/livox_lidar_*
```

预期输出（4 个文件）：

```
/usr/local/include/livox_lidar_api.h  
/usr/local/include/livox_lidar_def.h
/usr/local/lib/liblivox_lidar_sdk_shared.so  
/usr/local/lib/liblivox_lidar_sdk_static.a
```

## 1.3 准备 livox_ros_driver2

这个驱动仓库同时支持 ROS 1 和 ROS 2，需要用官方脚本切换到 ROS 2 的消息定义和 launch 文件。在本机上执行：

```bash
cd /path/to/workspace/src/livox_ros_driver2
./build.sh jazzy
```

`build.sh jazzy` 会依次做三件事，理解它比盲目执行更重要：

1. **清空工作空间的 `build/`、`devel/`、`install/`** —— 所以要在**其他包构建之前**运行本步骤（本章顺序已保证）；
2. 把 ROS 2 专用文件就位：`cp package_ROS2.xml package.xml`、`cp -rf launch_ROS2/ launch/`；
3. 执行 `colcon build --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy`（这两个 CMake 开关控制 ROS 2 消息类型的链接方式，后面第 2 章构建时也要带上）。

**验证**：

```bash
ls ~/Develop/planner_ws/install | grep livox
```

预期输出包含：

```
livox_ros_driver2
```

> 📌 如果你不想用 `build.sh`（比如怕它清掉已有构建产物），可以手动执行等价步骤：
>
> ```bash
> cd ~/Develop/planner_ws/src/livox_ros_driver2
> cp -f package_ROS2.xml package.xml
> cp -rf launch_ROS2/ launch/
> cd ~/Develop/planner_ws
> colcon build --packages-select livox_ros_driver2 \
>     --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
> ```

## 1.4 安装 GTSAM 4.3.0

GTSAM 是 SLAM（VoxelSLAM）用的因子图优化库，同样**系统级安装到 `/usr/local`**。

> 📌 版本说明：VoxelSLAM 官方 README 写的是 GTSAM 4.2，但本工作空间**实际使用并验证的是 4.3.0**（`src/gtsam` 已检出 tag `4.3.0`，工作区构建通过）。跟随本文档请用 4.3.0。

【本机】

```bash
cd ~/Develop/planner_ws/src/gtsam
git status    # 确认显示 HEAD detached at 4.3.0（或类似字样）
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install
sudo ldconfig
```

编译 GTSAM 需要几分钟到十几分钟（看 CPU），期间可以去泡杯茶。

预期输出（`make install` 末尾）：

```
-- Installing: /usr/local/lib/libgtsam.so.4.3.0
...
-- Installing: /usr/local/lib/cmake/GTSAM/GTSAMConfig.cmake
```

**验证**：

```bash
ls /usr/local/lib/libgtsam.so* /usr/local/lib/cmake/GTSAM
```

预期输出：

```
/usr/local/lib/libgtsam.so  /usr/local/lib/libgtsam.so.4  /usr/local/lib/libgtsam.so.4.3.0
/usr/local/lib/cmake/GTSAM:
GTSAMConfig.cmake ...
```

> 💡 如果 `git status` 不是 4.3.0：`git fetch --tags && git checkout 4.3.0` 后重来。

## 1.5 全部完成的检查清单

逐条执行，全部通过再进入第 2 章：

```bash
# ① 系统库
dpkg -l | grep -c -E "libeigen3-dev|libpcl-dev|libboost-all-dev|libtbb-dev|libarmadillo-dev"   # 预期：5

# ② Livox SDK
ls /usr/local/lib/liblivox_lidar_sdk_shared.so && echo OK_LIVOX      # 预期：OK_LIVOX

# ③ 驱动已切到 ROS 2 版（package.xml 里应有 rclcpp）
grep -c rclcpp ~/Develop/planner_ws/src/livox_ros_driver2/package.xml   # 预期：≥1

# ④ GTSAM
ls /usr/local/lib/libgtsam.so.4.3.0 && echo OK_GTSAM                  # 预期：OK_GTSAM
```

下一章：[2-build.md](2-build.md) — 构建整个工作空间。
