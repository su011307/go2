# 2. 构建工作空间

## 2.1 ros依赖

在本机上执行：

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## 2.2 构建

在本机上执行

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip gtsam \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
```