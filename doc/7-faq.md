# 7. 键位速查、排障与安全

## 7.1 键盘键位速查（真机遥控）

| 键 | 作用 |
|---|---|
| `W` / `S` | 前进 / 后退（上限 0.3 m/s） |
| `A` / `D` | 左移 / 右移（上限 0.2 m/s） |
| `Q` / `E` | 左转 / 右转（上限 0.5 rad/s） |
| `M` | 停车并进入**手动模式** |
| `P` | 停车并进入**规划模式**，等待新目标（然后去 RViz 点 2D Goal） |
| `空格` | **锁存软急停**：请求 StopMove（停车） |
| `R` | 解除软急停，回到暂停（之后还要按 `M` 或 `P` 选模式） |
| `Esc` / `Ctrl+C` | 请求停车并退出键盘 |

使用须知：

- 键盘终端**必须保持输入焦点**；失焦后心跳失效，执行器自动暂停；
- 采用「单轴按键」模式：靠系统的按键重复刷新速度，**0.25 秒没有运动键就发送零速度**。初次按住、按键重复还没开始的瞬间可能短暂停车，属正常现象；
- 手动和规划模式**都要求 SLAM 状态 READY**；断线重连后必须显式重新选模式（`M`/`P`）；
- 进入规划模式后在 RViz 重新点目标，**旧轨迹不会继续执行**；
- 同时只能开一个键盘会话（有 `/tmp/go2_keyboard.lock` 锁）。

## 7.2 排障

### 真机 / 双机

| 现象 | 可能原因 | 解法 |
|---|---|---|
| `/go2/input_status` 一直是 `WAITING_FOR_SLAM` | ① Jetson 缺雷达网主机地址（`192.168.1.50`），Livox SDK 初始化失败，**节点在但没有点云/IMU 发布者**；② 传感器适配器把 IMU 频率拖垮（历史问题：Python 实现压到 3–4 Hz，已改为 C++ `sensor_input_bridge_node`） | ① 按 [5-connection.md](5-connection.md) 5.3 补地址并 `ping 192.168.1.161`；② 确认在跑的是 C++ 节点、`ros2 topic hz /go2/validated/imu` ≈ 200 Hz |
| `/livox/lidar` 没数据 | 网络不通 / 配置文件 IP 不对 / 主机地址缺失 | 5.3、5.4 节逐项验证：`ip -4 address show`、`ping`、`MID360_config.json` 的 host/lidar IP |
| 本机 RViz 空白、无点云 | SSH 流没就绪（15 秒超时）/ 查看器参数给错 | 确认 `local_viewer.py` 第二参数是**本机**工作空间绝对路径；断线后**重启查看器** |
| 目标点发了没反应 | 不在规划模式 / 目标落在障碍或未知区 / 目标没回传到 Jetson | 先按 `P`；`ros2 topic echo /go2/planning/goal --once`（Jetson 上）验证回传；换个空旷目标 |
| 机器狗完全不动 | 执行器还在 `PAUSED` 或 dry-run / 没选模式 / 键盘失焦 | 看 `/execution/status`；按 `M` 或 `P`；点一下键盘终端拿焦点 |
| 按空格没停车 | 网络断 / SDK 异常 | **物理抱走机器狗**；事后查 `/execution/status`、`/execution/applied_cmd` |
| 报 `Another keyboard session is already running` | 上一个键盘会话异常退出，锁残留 | 确认没有别的键盘在跑：`rm /tmp/go2_keyboard.lock` |
| 执行器起不来，报 motion lock | `/tmp/go2_motion.lock` 残留 | 确认无其他会话后 `rm /tmp/go2_motion.lock` |
| SSH 断了 | 网络抖动 / 休眠 | 显示断就重启 `local_viewer.py`；键盘断则机器狗自动暂停，重连后重新 `M`/`P` |

### 仿真

| 现象 | 解法 |
|---|---|
| RViz 全空白 | Fixed Frame 设为 `world`；确认终端 A 的 `run.launch.py` 还在跑；看各 Display 有没有黄色警告 |
| 点了目标机器人不动 | `ros2 topic hz /quad_0/body_pose`（≈100 Hz）和 `/quad_0/cloud`（≈10 Hz）；`ros2 topic echo /planning/bspline --once` 看有没有轨迹；换空旷目标 |
| `use_gpu:=true` 启动失败 | 编译时没开 `-DUSE_GPU=ON`，缺 `opengl_render_node`。要么重编（见 2.4），要么运行时 `use_gpu:=false` |
| `pcd_map_file` 报错退出 | 必须是**存在**的 PCD 文件**绝对路径** |

### 构建

| 现象 | 解法 |
|---|---|
| `Could not find GTSAM` | [1-installation.md](1-installation.md) 1.4；`sudo ldconfig`；或加 `-DCMAKE_PREFIX_PATH=/usr/local` |
| `liblivox_lidar_sdk_shared.so not found` | 先装 Livox-SDK2（1.2），顺序必须是 SDK → 驱动 |
| 找不到 Armadillo / GLFW / GLEW | 1.1 节对应 apt 包 |
| Humble/Jazzy 混编报 cv_bridge 错 | 确认 `-DDISTRO_ROS=` 填的是**该机器**的发行版；`go2_bridge/compat/` 为兼容层预留位 |
| `ros2 bag play` 找不到消息类型 | bag 里是 Livox CustomMsg，需要先构建 `livox_ros_driver2` |

## 7.3 安全守则汇总（真机必背）

1. **dry-run 优先**：显示、状态、目标回传、六向运动、软急停全部在 dry-run 验收后，才允许 `dry_run:=false`；
2. **场地与人**：空旷平整地面；2 米清人；必须有监护人能物理干预；
3. **软急停 ≠ 急停**：空格是软件请求，物理抱走/机身断电才是最后防线；
4. **速度有钳位但不慢**：0.3 m/s 的机器狗足以绊倒人；
5. **失联即停**：键盘失焦、SSH 断开、SLAM 状态掉出 READY——任何一样发生就先停车再排查；
6. **改配置先 dry-run**：动过 `config/*.yaml`、雷达 IP、外参之后，重走一遍 6.5 的验收清单；
7. **旧轨迹不续跑**：模式切换/恢复后必须重新下目标，别指望它接着跑。

查参数、话题、许可证等细节 → [A-reference.md](A-reference.md)。
