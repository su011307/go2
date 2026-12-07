# Go2 路径规划与双机操作

Jetson 运行雷达驱动、SLAM、规划器、轨迹跟踪和键盘控制。本机运行 RViz，通过一个 SSH 进程接收显示数据并发送目标点。通信代码复用并简化自学长的 `tools/local_viewer`，已复制到本项目内。

```mermaid
graph TD
    rviz["本机 RViz"]
    go["Jetson"]
    term["本机键盘终端"]
    go -- "SSH stdout" --> rviz
    rviz -- "SSH stdin" --> go
    term -- "独立 SSH TTY" --> go
```

## 构建

假定 ROS、GTSAM、Livox SDK2 等依赖已准备好。两台机器各自原生构建，使用标准 build、install、log 目录。

Jetson 使用 Humble。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-skip gtsam \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
source install/setup.bash
```

本机使用 Jazzy。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip gtsam \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
source install/setup.bash
```

cv_bridge 的 Humble/Jazzy 头文件兼容由维护者处理。

## Jetson 启动

在项目根目录加载 `/opt/ros/humble/setup.bash` 和 `install/setup.bash`。Jetson 各终端使用 domain 10，ROS 通信限制在本机，双机之间通过 SSH 交换数据。

```bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_real.launch.py \
  livox_config:=/实际路径/MID360_config.json
```

此入口启动 MID360 驱动、SLAM、输入适配器和规划器。驱动使用 `CustomMsg`（`xfer_format=1`），SLAM 使用 `lidar_type=0`。JSON 模板在本项目的 `src/livox_ros_driver2/config/MID360_config.json`，主机和雷达 IP 按现场网络填写。

当前实机 MID360 为 `192.168.1.161`，配置中的主机地址为 `192.168.1.50`。Jetson 的 `enP8p1s0` 已在保留 `192.168.123.18/24` 的同时添加 `192.168.1.50/24`，并将附加地址保存到 NetworkManager 的 `Wired connection 1`。启动前用 `ip -4 address show dev enP8p1s0` 和 `ping 192.168.1.161` 确认地址与连通性。缺少主机地址会使 Livox SDK 初始化失败，节点虽存在但没有雷达和 IMU 发布者。

高频传感器过滤由 `sensor_input_bridge_node` 在 C++ 中处理，保留 `sensor_input_bridge.py` 兼容入口及原有参数、话题、点过滤和 IMU 覆盖检查。避免在 Python 中逐点转换完整 Livox 扫描，否则会阻塞 IMU 回调，导致过滤后的 IMU 频率不足和持续丢帧。

已有雷达驱动时设置 `use_livox_driver:=false`。默认话题为 `/livox/lidar` 与 `/livox/imu`，可通过 `lidar_topic`、`imu_topic` 指定。原始 Livox IMU 按 g 单位处理，若输入已转换成 m/s²，则设置 `imu_acc_unit_is_g:=false`。

另开 Jetson 终端，加载相同环境并启动执行器，默认 dry-run、初始暂停。

```bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_execution.launch.py
```

## 本机打开 RViz

本机先安装 `sshpass`（`sudo apt-get install sshpass`），再加载 `/opt/ros/jazzy/setup.bash` 和本机的 `install/setup.bash` 后运行，填写 SSH 地址和 Jetson 上项目的绝对路径。

```bash
ros2 run go2_bridge local_viewer.py user@jetson /绝对路径/planner_ws
```

查看器使用调试密码 `123` 自动登录 SSH，启动 Jetson 的 `stream_ros2.py`；收到首个心跳或显示消息后才打开本机 RViz。启动等待最多 15 秒，认证失败、远端退出或等待超时会报错并清理进程，不打开 RViz。远端仅加载系统 ROS 和项目 `install/setup.bash`。等待期间也可按 Ctrl+C 退出。关闭 RViz 或按 Ctrl+C 会结束 SSH 和远端流节点。连接断开时重新运行同一命令，旧目标不重发。

显示流采用学长的压缩帧协议。点云传元数据和原始数据，其他消息传字段字典，分别适配两端 ROS 消息定义。点云显示默认 2 Hz；每个话题保留待发的最新数据，Marker 的不同 ID 分别保留。显示数据来自 `world` 坐标系，使用本机接收时间显示，机器人以箭头表示。

RViz Fixed Frame 为 `world`。使用 2D Goal Pose 点选目标，查看器通过 SSH stdin 发送目标的 X/Y；Jetson 使用接收时间发布到 `/move_base_simple/goal`，现有规划器按当前车体高度处理目标 Z。收到 `Jetson received goal` 表示远端流节点已接收目标，规划输入适配器继续检查 READY 状态。

SSH 地址可以使用 `~/.ssh/config` 的主机别名。若需显式指定 SSH 端口，可设置 `GO2_SSH_PORT`。本机查看器默认使用独立 domain 20 和本机 ROS 发现。

## 本机打开键盘终端

在本机项目根目录运行，键盘节点实际运行在 Jetson。

```bash
bash src/go2_bridge/scripts/run_keyboard_ssh.bash user@jetson /绝对路径/planner_ws
```

也可在已有的交互式 SSH 终端加载 Jetson 环境后运行。

```bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 run go2_bridge go2_keyboard.py
```

| 按键 | 动作 |
| --- | --- |
| W / S | 前进／后退 |
| A / D | 左移／右移 |
| Q / E | 逆时针／顺时针旋转 |
| M | 停车并进入手动模式 |
| P | 停车并进入规划模式，等待新目标 |
| 空格 | 锁存软急停，请求 StopMove |
| R | 解除软急停并回到暂停 |
| Esc / Ctrl+C | 请求停车并退出键盘 |

键盘终端需保持输入焦点。采用单轴按键，依靠系统按键重复刷新，0.25 秒无运动键即发送零速度。终端无法直接提供松键事件，初次按住、系统按键重复尚未开始时，可能短暂停车。

手动和规划模式都要求 SLAM READY。键盘心跳失效后暂停，重新连接后需要显式选择模式。R 解除软急停后仍需 M 或 P。进入规划模式后，在 RViz 选择新目标，旧轨迹不会继续执行。

默认速度上限为前后 0.3 m/s、侧向 0.2 m/s、偏航 0.5 rad/s。`/execution/status` 显示模式与停车请求状态，`/execution/applied_cmd` 显示最终输出。软急停通过 SDK 请求停车，实际响应需现场验证。

## 实机走行与验收

先在 dry-run 中验证显示、目标、六个运动方向、模式切换和软急停，再退出 dry-run 执行器，在 Jetson 启动 live 模式。

```bash
ros2 launch go2_bridge go2_execution.launch.py \
  dry_run:=false network_interface:=enP8p1s0
```

网卡按实际机器人内网接口填写。现场有人监护时，先验证短距离平地走行和停车。关闭键盘 SSH 或中断 SLAM 后应暂停；恢复后需要重新选择模式。

2026-12-03 已通过真实双机验证：密码 `123` 自动登录、远端显示流就绪后启动 RViz、状态和空地图消息接收，以及关闭 RViz 和终端 Ctrl+C 后的双端进程清理。测试命令为 `ros2 run go2_bridge local_viewer.py go2 /home/unitree/syf/planner_ws`。

随后定位并修复了 `WAITING_FOR_SLAM` 的两个原因：Jetson 缺少 Livox SDK 配置的主机地址，以及 Python 输入适配器处理大点云时使 IMU 转发降到约 3–4 Hz。两端 `go2_bridge` 已重新编译。原生适配器通过有效扫描、点过滤、乱序/非法 IMU、等待覆盖、扫描重叠、覆盖不足、IMU 过期和扫描超时检查。

真实链路连续 20 秒保持 `READY`：原始及过滤后 IMU 约 200 Hz，原始及过滤后雷达、`/map_scan`、`/LIO/odom_vehicle`、`/LIO/odom_imu` 和 `/go2/planning/cloud` 约 10 Hz。时间戳无倒序，点云坐标有限、位姿四元数归一，点云与 SLAM TF 的最大时间差约 7.7 ms。地图和膨胀地图均非空，本机查看器已收到非空点云、地图及机器人位姿。Jetson 感知规划入口由后台进程运行，日志为 `/tmp/go2-perception-recovery.log`，启动进程 PID 记录在 `/tmp/go2-perception-recovery.pid`。

本次未发送目标点或运动命令，执行器保持 `PAUSED`，采样期间 `/execution/applied_cmd` 为零；真实目标回传和实机走行仍待上述流程验证。SLAM 的时间配对和车体安装偏置配置见 `config/go2_planner.yaml`；当前 GridMap 使用最近一次位姿回调，移动时需检查地图对齐。
