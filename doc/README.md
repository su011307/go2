# planner_ws 使用文档

这套文档面向**刚装好 ROS 2 Jazzy 的新手**，从零开始，带你把整套「四足机器人自主导航」系统跑起来：

**Livox MID360 雷达 → VoxelSLAM 建图/定位 → SCAN-Planner 局部规划 → Unitree Go2 机器狗走行**

全程分为两条路线，建议按顺序读完 0–3 章再选路线：

```mermaid
graph LR
    A[0 系统总览] --> B[1 依赖安装]
    B --> C[2 构建工作空间]
    C --> D[3 仿真上手]
    D --> E[4 SLAM 建图]
    D --> F[5 真机网络连接]
    F --> G[6 双机部署与实机运行]
    E --> G
    G --> H[7 键位与排障]
    A -.-> I[A 附录：参考表]
```

## 目录

| 文档 | 内容 | 你需要准备 |
|---|---|---|
| [0-overview.md](0-overview.md) | 系统是什么、硬件清单、架构、代码来源与许可证、术语表 | 无 |
| [1-installation.md](1-installation.md) | 安装 Livox-SDK2、livox_ros_driver2、GTSAM 等依赖 | Ubuntu 24.04 + ROS 2 Jazzy |
| [2-build.md](2-build.md) | 用 colcon 构建整个工作空间 | 完成第 1 章 |
| [3-simulation.md](3-simulation.md) | **新手第一课**：纯仿真跑通规划器 + RViz 发目标点 | 完成第 2 章 |
| [4-mapping.md](4-mapping.md) | 用 VoxelSLAM 建点云地图，喂给规划器 | 完成第 2 章 |
| [5-connection.md](5-connection.md) | 连接真机：机器狗网卡、Livox 雷达网络配置 | Go2 + MID360 实物 |
| [6-go2-real-robot.md](6-go2-real-robot.md) | 双机部署（Jetson + 本机），dry-run 验收，实机走行 | 完成第 5 章 |
| [7-faq.md](7-faq.md) | 键位速查、常见问题排障、安全守则 | 遇到问题时翻 |
| [A-reference.md](A-reference.md) | 节点/话题/配置/许可证速查表 | 需要查细节时翻 |

## 文档约定

1. **命令前的标记表示在哪执行**：
   - `【本机】` = 你的笔记本/台式机（Ubuntu 24.04 + ROS 2 Jazzy）
   - `【Jetson】` = 机器狗身上或随身携带的 Jetson 计算单元（Ubuntu 22.04 + ROS 2 Humble）
   - 没有标记的，默认在本机、在工作空间根目录（`~/Develop/planner_ws`，按你的实际路径替换）执行。
2. **每个操作后面都有「验证」小节**，给出预期输出。看不到预期输出就不要往下走，先去 [7-faq.md](7-faq.md) 对照排查。
3. **可信度标注**：
   - ✅ = 在本工作空间实际验证过（编译通过 / 命令实测 / 有真实运行记录）
   - ❓ = 根据代码和上游文档整理，未逐条实测，照做时留意偏差
4. **⚠️ 红色警告** = 涉及真机运动安全，务必逐字读完再操作。
5. 终端里 `$` 开头的行是注释性质的说明，不要复制；代码块里的命令可以直接整块复制。

## 验证状态一览

| 环节 | 状态 | 依据 |
|---|---|---|
| 依赖安装（Livox-SDK2 / GTSAM 4.3.0 系统级安装） | ✅ | `/usr/local` 下安装产物实测存在 |
| 工作空间全量 colcon 构建（Jazzy） | ✅ | `install/` 下 20+ 包构建产物 |
| launch 文件参数 | ✅ | `ros2 launch scan_planner run.launch.py --show-args` 实测 |
| 仿真 demo 端到端运行 | ❓ | 流程与上游 README 一致，首次运行如遇问题见第 3 章排障 |
| VoxelSLAM bag 回放建图 | ❓ | 同上 |
| 真机双机链路（显示/状态/SLAM READY） | ✅ | 2026-12-03 真实双机验证记录（见 `src/go2_bridge/README.md`） |
| 真机目标点回传与实机走行 | ❓ | 上述验证中未发送目标与运动命令，按第 6 章流程现场验证 |

## 约定的目录

除非特别说明，所有命令中的工作空间根目录写作 `~/Develop/planner_ws`。如果你放在别处，把路径替换成你自己的即可。
