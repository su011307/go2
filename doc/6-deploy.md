# 6. 双机部署与实机运行

> **本章目标**：Jetson 跑感知+SLAM+规划+执行，本机跑 RViz 看画面、点目标、按键盘，让 Go2 真正走起来。
> **前提**：[5-connection.md](5-connection.md) 全部检查项通过；两台机器都完成了 [2-build.md](2-build.md) 级别的构建（Jetson 是 Humble 版，见 6.2）。

> ⚠️ **安全须知（先读完再动手）**
>
> 1. 本系统执行器默认 **dry-run（空跑）**：只计算不发指令。**任何实机运动之前，必须先完整走完 6.5 的 dry-run 验收清单**；
> 2. 实机走行选**空旷平整场地**，周围 **2 米内清人**，现场必须有人能随时**物理按住/抱起机器狗**或**按机身急停**；
> 3. 软急停（键盘空格）只是「请求停车」，依赖网络和 SDK，**不能替代物理手段**；
> 4. 速度上限已被钳位（前后 0.3 m/s、侧向 0.2 m/s、偏航 0.5 rad/s），但仍足以让机器狗绊倒人；
> 5. 任何异常（通信断、SLAM 丢失、键盘失焦）第一时间软急停 → 无效则物理抱走 → 断电。

## 6.1 双机架构 30 秒回顾

- **Jetson**（机器狗身上，ROS 2 **Humble**）：`ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1`，运行雷达驱动 → 传感器过滤 → VoxelSLAM → 规划器 → 轨迹控制 → 速度桥；
- **本机**（ROS 2 **Jazzy**）：`ROS_DOMAIN_ID=20`（也限制本机），运行 `local_viewer.py`——通过 **SSH 登录 Jetson** 跑一个流转发脚本，把 8 个显示话题经 SSH 管道传回本机重新发布，同时把你在 RViz 点的目标点传回 Jetson；
- **为什么不直接跨机 ROS 2 通信**：避免 DDS 跨机的组播/防火墙/时钟坑。代价：本机只能看到被转发的话题，且 SSH 断了显示就断（重启查看器即可）。

## 6.2 两台机器分别构建

**同一个工作空间需要在两台机器上各有一份**（Jetson 上的路径比如 `/home/unitree/syf/planner_ws`，本机 `~/Develop/planner_ws`）。代码同步方式随意（git / scp / U 盘）。

【Jetson】（Humble）

```bash
cd ~/planner_ws                     # Jetson 上的工作空间路径
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-skip gtsam \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
source install/setup.bash
```

【本机】（Jazzy）——如果已按第 2 章构建过，跳过：

```bash
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-skip gtsam \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
source install/setup.bash
```

要点：

- **GTSAM 在 Jetson 上也要装**（VoxelSLAM 要用，见 [1-installation.md](1-installation.md) 第 1.4 节，但**构建时 skip**：它是系统库不是 colcon 包）；
- `-DDISTRO_ROS=` 必须填**本机对应的发行版**，它控制 livox 驱动消息类型的链接方式；
- `go2_bridge` 里的 `third_party/unitree_sdk2` 自带预编译库（x86_64 和 aarch64 都有），无需单独安装 Unitree SDK；
- cv_bridge 在 Humble/Jazzy 之间的头文件差异由 `go2_bridge/compat/` 兼容层处理（当前为空目录，说明现行代码两边可直接编译）。

## 6.3 启动顺序（共 4 步，别跳步）

### ① Jetson：感知 + SLAM + 规划

【Jetson】终端 1：

```bash
cd ~/planner_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_real.launch.py \
    livox_config:=$HOME/planner_ws/src/livox_ros_driver2/config/MID360_config.json
```

这一条命令串起了整条感知规划链：MID360 驱动（CustomMsg）→ `sensor_input_bridge_node`（点云/IMU 过滤校验）→ VoxelSLAM → `planning_input_bridge.py`（把 SLAM 输出适配成规划器输入）→ `scan_planner_node`。

**验证**（【Jetson】新开终端，同样 source + export）：

```bash
ros2 topic hz /livox/lidar            # ~10 Hz
ros2 topic hz /go2/validated/imu      # ~200 Hz
ros2 topic hz /LIO/odom_vehicle       # ~10 Hz（SLAM 位姿输出）
ros2 topic echo /go2/input_status --once   # 状态 JSON
```

`/go2/input_status` 显示 **`READY`** 才能继续。如果是 `WAITING_FOR_SLAM`，去 [7-faq.md](7-faq.md) 对照两个已知原因。

### ② Jetson：执行器（默认 dry-run）

【Jetson】终端 2：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_execution.launch.py
```

预期：执行器启动并保持 **`PAUSED`**（初始暂停，等你选模式）。dry-run 模式下 `/execution/applied_cmd` 始终为零——这正是要它在验收期保持的样子。

### ③ 本机：RViz 查看器

【本机】安装一次性依赖并启动：

```bash
sudo apt-get install -y sshpass
cd ~/Develop/planner_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run go2_bridge local_viewer.py 用户名@Jetson的IP ~/Develop/planner_ws
#                            ↑ SSH 登录 Jetson            ↑ 本机工作空间绝对路径
# 实测过的例子：ros2 run go2_bridge local_viewer.py go2 /home/unitree/syf/planner_ws
```

（`go2` 这样的 SSH 别名可以写进 `~/.ssh/config`；非默认端口用环境变量 `GO2_SSH_PORT` 指定。）

预期：先连 SSH、等远端显示流就绪（15 秒超时），然后**自动弹出 RViz**，能看到点云地图、机器人位置标记。RViz 里的 **2D Goal Pose** 就是给规划器下目标的入口。

> 💡 注意两点：`local_viewer.py` 的第二个参数是**本机**工作空间路径（它要在本机重新发布话题）；SSH 断线后显示会停，**重启查看器**即可，旧目标不会自动重发。

### ④ 本机：键盘遥控

【本机】再开一个终端：

```bash
cd ~/Develop/planner_ws
bash src/go2_bridge/scripts/run_keyboard_ssh.bash 用户名@Jetson的IP ~/Develop/planner_ws
```

（等价于 SSH 到 Jetson 后 `ros2 run go2_bridge go2_keyboard.py`。）键位见 [7-faq.md](7-faq.md) 速查表。**键盘终端必须保持焦点**，失焦 = 停车。

## 6.4 各机器的终端全景（对照用）

| 位置 | 终端 | 跑什么 | 丢了会怎样 |
|---|---|---|---|
| Jetson | 1 | `go2_real.launch.py` | 感知/规划全断，执行器收不到轨迹 |
| Jetson | 2 | `go2_execution.launch.py` | 机器狗失去控制（默认 dry-run 无影响） |
| 本机 | 3 | `local_viewer.py` | 显示断、目标发不出（重启查看器恢复） |
| 本机 | 4 | `run_keyboard_ssh.bash` | 手动控制断（心跳失效自动暂停） |

## 6.5 dry-run 验收清单（实机前必做）

全部在 dry-run（默认）下完成，每项打勾：

- [ ] RViz 显示：非空点云地图 + 机器人位姿箭头随机器狗移动而更新
- [ ] 状态就绪：`/go2/input_status` 连续 20 秒保持 `READY`（`ros2 topic echo /go2/input_status`）
- [ ] 模式切换：键盘 `M`（手动）/ `P`（规划）切换，`/execution/status` 里模式随之变化
- [ ] 六向运动：`W/S`（前后）、`A/D`（左右）、`Q/E`（旋转），`/execution/applied_cmd` 出现对应数值
- [ ] 目标回传：RViz 点 2D Goal，【Jetson】`ros2 topic echo /go2/planning/goal --once` 能收到坐标（发目标前按 `P` 进入规划模式）
- [ ] 软急停：按空格 → `/execution/status` 显示停车请求、`applied_cmd` 归零；按 `R` 恢复后仍需重新 `M` 或 `P` 选模式
- [ ] 断连保护：关掉键盘 SSH / Ctrl+C，执行器进入暂停

> ❓ **如实说明**（据 `src/go2_bridge/README.md` 的 2026-12-03 验证记录）：当时已实测通过的是——双机链路、显示流、状态消息、SLAM 连续 20 秒 READY（雷达/IMU/位姿频率全部正常、时间戳无倒序）、双端进程清理；**未发送目标点和运动命令**，即上面清单中「目标回传」「六向运动」两项的实机闭环尚未验证过，「真实目标回传和实机走行仍待验证」。你做验收时这两项请格外仔细。

## 6.6 实机走行

dry-run 清单全勾后，退出 Jetson 终端 2 的执行器（Ctrl+C），换 live 模式重启：

【Jetson】

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
ros2 launch go2_bridge go2_execution.launch.py \
    dry_run:=false network_interface:=enP8p1s0
```

> ⚠️ `network_interface` 填机器狗内网的网卡名（Jetson 上默认 `enP8p1s0`，用 `ip -4 address show` 确认）。速度指令经 Unitree SDK（DDS domain 0）直发机器狗，**这一步开始机器狗真的会动**。

建议首次实机流程：

1. 键盘 `R` 解除暂停 → `M` 进手动 → 轻点 `W` 前进一小步 → 空格停车；
2. `P` 进规划模式 → RViz 点一个 **2 米内、空旷**的目标 → 观察机器狗起步、走位、停稳；
3. 途中任何犹豫 → 空格软急停；失效 → 物理抱走。

## 6.7 关闭与善后

- 正常收工：先键盘 `Esc` 停车退出 → 关 RViz（查看器自动清理两端进程）→ Ctrl+C 两个 Jetson launch；
- 意外中断后：重新执行 6.3 的 ①～④ 即可，无需重启机器狗；
- 执行器有运动锁文件 `/tmp/go2_motion.lock`，异常残留导致起不来时：`rm /tmp/go2_motion.lock`（确认没有别的会话在用）；
- 有记录表明感知入口可后台化运行，日志在 Jetson 的 `/tmp/go2-perception-recovery.log`。

下一章：[7-faq.md](7-faq.md) — 键位速查与排障。
