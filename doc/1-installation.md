# 1. 安装依赖

> 确保装好了ubuntu2404、ros2 jazzy和ros-dev-tools。[官方安装指南](https://docs.ros.org/en/jazzy/Installation/)

本章共 4 步，**顺序不能打乱**：

```mermaid
graph LR
    A[系统依赖] --> B[Livox-SDK2]
    B --> C[livox_ros_driver2]
    C --> D[GTSAM]
```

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

如果需要使用 GPU 渲染，安装：

```bash
sudo apt install -y libglew-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev
```

## 1.2 Livox-SDK2

需要注意顺序，SDK 必须先于 ROS2 驱动安装

Livox-SDK2 需要安装到 **系统目录 `/usr/local`**，在本机上执行：

```bash
cd /path/to/workspace/src/Livox-SDK2
mkdir -p build && cd build
cmake .. && make -j8  # 取决于电脑配置, 一般用物理核心数或核心数+1, 语法是 -j<线程数>
sudo make install
```

## 1.3 livox_ros_driver2

这个驱动仓库同时支持 ROS 1 和 ROS 2，需要用官方脚本切换到 ROS 2 的消息定义和 launch 文件。在本机上执行：

```bash
cd /path/to/workspace/src/livox_ros_driver2
./build.sh jazzy
```

## 1.4 GTSAM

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
