# 5. 真机网络连接

> **本章目标**：把你的电脑、机器狗、雷达三者的网络打通，做到「ping 得通、驱动起得来」。
> **前提**：有 Go2 机器狗和 Livox MID360 实物。只玩仿真可以跳过本章。
> **核心认知**：真机系统里其实有**两张网**，别搞混——

| 网络 | 网段（默认） | 连的是谁 | 用途 |
|---|---|---|---|
| **机器狗内网** | `192.168.123.x/24` | 本机/Jetson ↔ Go2 本体 | 运动控制（Unitree SDK） |
| **雷达网** | `192.168.1.x/24` | Jetson ↔ Livox MID360 | 点云 + IMU 数据 |

```mermaid
graph LR
    PC[本机<br/>192.168.123.51] ---|USB 网卡| DOG[Go2 本体<br/>192.168.123.161]
    JET[Jetson<br/>192.168.123.18 + 192.168.1.50] ---|机内网络| DOG
    JET ---|以太网| LIDAR[Livox MID360<br/>192.168.1.161]
```

> 📌 IP 是「默认/本文档所用」的值。你的机器狗型号或现场网络可能不同，**以宇树/路特斯官方文档和设备标签为准**，下文把改动点都标了出来。

## 5.1 启动机器狗

1. 给 Go2 充满电、开机（短按电源键，听到提示音）；
2. 等机器狗站立进入待机状态（默认趴卧/站立因型号而异）；
3. 用网线把 **Go2 的网口** 和电脑的 **USB 网卡** 连起来（机载 Jetson 在机器狗内部已直连）。

## 5.2 配置本机网卡（连机器狗内网）

【本机】先找到你的网卡名：

```bash
nmcli dev | grep ethernet
```

预期输出（网卡名因机器而异）：

```
enx842141f2710c  ethernet  不可用  --
```

记住 `enx` 开头（或 `enp`/`eth`）的那串名字，然后新建连接：

```bash
sudo nmcli con add \
    ifname enx842141f2710c \
    con-name Go2 \
    type ethernet \
    ipv4.address 192.168.123.51/24 \
    ipv4.method manual
```

逐个参数解释：

| 参数 | 填什么 |
|---|---|
| `ifname` | 上一步查到的网卡名 |
| `con-name` | 连接的名字，随便取（纯英文，如 `Go2`） |
| `ipv4.address` | **本机这块网卡自己的地址**：填机器狗网段里一个空闲地址，`/24` 不能漏。宇树内网惯用主机地址如 `192.168.123.51/24` |
| `ipv4.method` | `manual`（静态 IP，不做 DHCP） |

**验证**：

```bash
nmcli con up Go2
ping -c 3 192.168.123.161     # Go2 本体；不通就试 192.168.123.18（机载 Jetson）
```

预期输出：

```
64 bytes from 192.168.123.161: icmp_seq=1 ttl=64 time=0.5 ms
...
```

> 🐛 ping 不通？依次检查：网线插好且网卡灯亮（`nmcli dev` 显示 `已连接`）→ IP 网段一致（第三段都是 `123`）→ 机器狗确实已开机 → 换个空闲地址（如 `.52`）→ 关掉该网卡的 VPN/代理。

## 5.3 配置 Jetson 网卡（连雷达 + 机器狗内网）

机载 Jetson 的 `enP8p1s0` 网口同时承载两张网：它本来就有机器狗内网地址（如 `192.168.123.18/24`），需要**额外添加**雷达网地址 `192.168.1.50/24`。

【Jetson】（通过 SSH 登录操作）

```bash
# 看当前地址，确认 192.168.123.18/24 还在
ip -4 address show dev enP8p1s0

# 给同一块网卡追加雷达网地址（保留原地址！）
sudo nmcli con mod "Wired connection 1" +ipv4.addresses 192.168.1.50/24
sudo nmcli con up "Wired connection 1"

# 验证：两个地址都在
ip -4 address show dev enP8p1s0
# 验证：雷达通
ping -c 3 192.168.1.161
```

预期输出：`ip -4 address show` 同时列出 `192.168.123.18/24` 和 `192.168.1.50/24`；ping 通 `192.168.1.161`。

> ⚠️ **踩坑实录（2026-12-03 真实验证）**：如果 Jetson 上缺少雷达网主机地址（`192.168.1.50`），Livox SDK 会初始化失败——**节点能起来，但没有任何点云/IMU 发布者**，后续表现为规划器一直 `WAITING_FOR_SLAM`。所以这一步的 ping 验证务必做。

## 5.4 检查/修改雷达配置文件

雷达驱动的网络参数在 JSON 配置里。本工作空间的 `src/livox_ros_driver2/config/MID360_config.json` 已按现场修改：

```json
"host": {
    "cmd_data_ip": "192.168.1.50",
    "push_msg_ip": "192.168.1.50",
    "point_data_ip": "192.168.1.50",
    "imu_data_ip": "192.168.1.50",
    ...
},
"lidar": [
    {
        "ip": "192.168.1.161",
        ...
    }
]
```

对照规则：

- `host` 的四个 IP = **Jetson 网卡的雷达网地址**（5.3 步配的 `192.168.1.50`）；
- `lidar.ip` = **雷达自己的 IP**（出厂默认多为 `192.168.1.1xx`，见设备标签/上位机）；
- 两者必须同网段。你的现场网络不同就改这两处，改完保存。

**验证**（驱动冒烟测试，雷达数据真的来了）：

【Jetson】

```bash
source /opt/ros/humble/setup.bash
source ~/planner_ws/install/setup.bash       # Jetson 上的工作空间路径，按实际填写
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

另一个终端：

```bash
ros2 topic hz /livox/lidar     # 预期 ~10 Hz
ros2 topic hz /livox/imu       # 预期 ~200 Hz
```

> 📌 只有本机、没有 Jetson？把 5.3 的地址配置和这个冒烟测试放在**本机**做（网卡换成你 5.2 的 USB 网卡、雷达网地址自行规划），一样能先验证雷达，见 [4-mapping.md](4-mapping.md) 的录 bag 环节。

## 5.5 完成检查清单

| 检查 | 命令 | 预期 |
|---|---|---|
| 本机 ↔ 机器狗 | 【本机】`ping -c 3 192.168.123.161` | 通 |
| Jetson ↔ 机器狗 | 【Jetson】`ping -c 3 192.168.123.161` | 通 |
| Jetson ↔ 雷达 | 【Jetson】`ping -c 3 192.168.1.161` | 通 |
| 雷达数据 | 【Jetson】`ros2 topic hz /livox/lidar` | ~10 Hz |

全绿 → 进入 [6-go2-real-robot.md](6-go2-real-robot.md)。
