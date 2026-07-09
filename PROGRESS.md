# 项目进展记录

> 格式: `日期 | Phase.Step | 状态 | 耗时 | 备注`
> 状态: ✅完成 ⏳进行中 ❌阻塞 ⏸️暂停

---

## 2026-07-08 | 初始化 | ✅ | — | 项目规划完成

- 完成 5 个参考项目的全面探索分析
- 创建 7 阶段逐步验证方案
- 初始化项目结构和记忆文件

---

## Phase 0: 工作空间初始化

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| 0708 | 0.1 创建 workspace | ✅ | `ws_fastlio_nav/src/` 就绪 |
| 0708 | 0.2 确认环境依赖 | ✅ | 见下方详细报告 |
| | 0.3 Git 初始化 | ⏳ | .gitignore 已创建 |

### 0.2 环境依赖确认详情

**运行环境**: Docker 容器 `35cf366918e7`, Ubuntu 24.04
**路径映射** (宿主机→容器):
- `fastlio_nav` → `/workspace/ros2/IsaacSim-ros_workspaces/fastlio_nav/`
- `fastlio_sim` → `/workspace/ros2/fastlio_sim/`
- `h1_navigation` → `/workspace/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/h1_navigation/`
- `h1_nav2.usd` → `/workspace/ros2/IsaacSim-ros_workspaces/h1_nav2.usd`
- `g1_fastlio` → `/workspace/ros2/g1_fastlio/`

| 依赖项 | 状态 | 详情 |
|--------|------|------|
| Isaac Sim 5.1 | ✅ | `/isaac-sim/python.sh` 可用, RTX 5090, Python 3.11 |
| ROS2 Jazzy | ✅ | `/opt/ros/jazzy/setup.bash` 可用, Python 3.12 |
| fast_lio (v1) | ✅ | `/root/ros2_ws/` 已编译, `fastlio_mapping` 可执行 |
| livox_ros_driver2 | ✅ | `/root/ros2_ws/` 已编译 |
| pc2_to_custommsg | ✅ | `/root/ros2_ws/` 已编译 |
| FASTLIO2_ROS2 | ⚠️ | 源码在 `/workspace/ros2/g1_fastlio/`, **未编译** |
| h1_fullbody_controller | ✅ | jazzy_ws install 中可用 |
| h1_navigation | ✅ | jazzy_ws install 中可用 |
| h1_odom_publisher | ✅ | jazzy_ws install 中可用 |
| LidarRtx (isaacsim.sensors.rtx) | ✅ | SimApp 初始化后可导入 |
| 参考: rtx_lidar_backend.py | ✅ | `/workspace/ros2/fastlio_sim/scripts/` 可用 |
| 参考: isaacsim_slam.yaml | ✅ | `/workspace/ros2/fastlio_sim/config/` 可用 |
| 参考: g1_nav2_bringup | ✅ | `/workspace/ros2/g1_fastlio/` 可用 |
| 参考: h1_nav2.usd | ✅ | 81KB binary USD, warehouse 场景 |

### 当前架构对照

```
H1 + Nav2 (现有):
  Isaac Sim → /scan (mid360 LaserScan) → scan_stabilizer → /scan_stabilized
  Isaac Sim → /imu (D455 IMU)
  Isaac Sim → TF world→pelvis → h1_odom_publisher → /odom
  /scan_stabilized + /odom → AMCL → map→odom TF
  Nav2: AMCL + DWB + map_server + lifecycle

需要新增 (Phase 1):
  Isaac Sim → RTX Lidar → /livox/lidar/pointcloud (PointCloud2, 3D)
  Isaac Sim → 新增独立IMU → /imu/data (200Hz, 用于Fast-LIO)

Fast-LIO v1 (Phase 2):
  输入: /livox/lidar/pointcloud + /imu/data
  输出: /Odometry, /Laser_map, /path, TF odom→lio_body
  配置: lidar_type=0 (PointCloud2直连, 无需converter)
```

---

## Phase 1: GPU RTX LiDAR + IMU → H1 场景

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| 0708 | 1.1 分析 H1 现有传感器 | ✅ | mid360→/scan, D455 IMU→/imu |
| 0708 | 1.2 创建 RTX LiDAR 脚本 | ✅ | h1_fastlio_sim.py + rtx_lidar_backend.py |
| 0708 | 1.3 配置 IMU | ✅ | ImuSim 从 pelvis world pose 计算 |
| 0708 | 1.4 创建传感器包 | ✅ | h1_ros2_bridge.py + h1_fastlio.yaml |
| 0708 | 1.5 运行时验证 | ✅ | 见下方详细报告 |

### 1.5 运行时验证详情

**启动序列测试 (2026-07-08)**:

| 终端 | 命令 | 结果 |
|------|------|------|
| T1 (bridge) | `python3 h1_ros2_bridge.py` | ✅ TCP 9876 监听正常 |
| T2 (Isaac Sim) | `/isaac-sim/python.sh h1_fastlio_sim.py` | ✅ 场景加载+传感器就绪 |
| T3 (Fast-LIO) | `ros2 launch fast_lio mapping.launch.py` | ⏳ 下一步执行 |

**验证结果**:

| 项目 | 状态 | 详情 |
|------|------|------|
| Pelvis 识别 | ✅ | `/World/warehouse/h1_ROS/pelvis` |
| RTX LiDAR | ✅ | 40/128 emitters, 20Hz配置, 40m |
| LiDAR 点云 | ✅ | `/livox/lidar/pointcloud`, ~2776 pts/frame, frame=`livox_frame` |
| IMU 数据 | ✅ | `/imu/data`, 200Hz, frame=`imu_frame` |
| TF: pelvis→livox | ✅ | (0.3, 0.0, 0.8) |
| TF: pelvis→imu | ✅ | (0.0, 0.0, 0.4) |
| 首帧点云 | ✅ | 16276 pts (初始), z=[-1.859, 9.436] |
| TCP Bridge | ✅ | Isaac Sim → TCP 127.0.0.1:9876 → ROS2 |

**⚠️ 已知问题**:
- LiDAR 实际频率 ~2.4Hz (目标 10Hz)，仿真未达实时，可能是性能瓶颈或 RTX LiDAR fps 配置
- 有两个 Isaac Sim 实例在运行 (旧 PID 290645 + 新 PID 302804)，可能竞争 GPU 资源

### 1.1 H1 现有传感器分析

**当前 H1 场景传感器** (从 h1_nav2.usd strings提取):
- `mid360` LiDAR → `/scan` (LaserScan, 2D)
- IMU (D455内置) → `/imu` (频率未确认)
- D455 深度相机 → 图像话题
- Contact sensor (RL训练用)

**当前 Nav2 launch 数据流**:
- `/scan` → `scan_stabilizer` (投影到水平面, 补偿骨盆晃动) → `/scan_stabilized`
- `/imu` → EKF (可选模式) + H1 fullbody controller
- `/odom` ← `h1_odom_publisher` 从 Isaac Sim GT TF 计算
- AMCL: ← `/scan_stabilized` + TF `/odom` → 发布 `map→odom`

**方案决定**:
- RTX LiDAR: 基于 `fastlio_sim/rtx_lidar_backend.py` 创建, 挂载在 pelvis 上
- IMU: **新增** pelvis 上独立 IMU, 不依赖 D455 内置 IMU
- 数据桥接: 沿用 fastlio_sim 的 TCP Bridge 架构 (Isaac Sim Py3.11 → TCP → ROS2 Py3.12)
- 不修改 h1_nav2.usd: 创建单独的传感器脚本 + Isaac Sim 加载 scene + 添加传感器

---

## Phase 2: Fast-LIO 跑通

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| 0708 | 2.1 Fast-LIO 安装 | ✅ | `/root/ros2_ws` fastlio_mapping 已编译 |
| 0708 | 2.2 Fast-LIO 参数配置 | ✅ | h1_fastlio.yaml, lidar_type=0, extrinsic_T=[0.3,0,0.4] |
| 0708 | 2.3 外参计算 | ✅ | LiDAR(0.3,0,0.8) - IMU(0,0,0.4) = (0.3,0,0.4) |
| 0708 | 2.4 Mapping 启动验证 | ⚠️ | 见下方详细报告 |

### 2.4 Mapping 启动验证详情

**启动命令**:
```bash
source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py \
    config_path:=/workspace/ros2/IsaacSim-ros_workspaces/fastlio_nav/config \
    config_file:=h1_fastlio.yaml rviz:=false
```

**验证结果**:

| 项目 | 状态 | 详情 |
|------|------|------|
| `/laser_mapping` 节点 | ✅ | 运行中，订阅 LiDAR+IMU |
| `/Odometry` | ✅ | camera_init→body, ~2Hz, 持续输出 |
| `/Laser_map` | ✅ | camera_init frame, 持续累积 (20k→21.8k pts) |
| `/cloud_registered` | ✅ | camera_init frame, ~219 pts/frame |
| `/cloud_registered_body` | ✅ | body frame 点云 |
| `/cloud_effected` | ✅ | 运动补偿后点云 |
| `/path` | ⚠️ | 偶尔发布 |
| `/tf` (camera_init→body) | ✅ | Fast-LIO 里程计 TF 正常 |
| `/map_save` 服务 | ✅ | 可保存 PCD 地图 |

**⚠️ 关键问题: 机器人坠落**:
- H1 fullbody controller 未启动
- `/joint_states` 未发布（Isaac Sim 内 ROS2 bridge extension 未加载）
- 机器人受重力坠落导致 z 漂移 (-5.76→-6.55m)
- **根因**: `isaacsim.ros2.bridge` extension 未在场景 action graph 中启用
- **影响**: 地图无导航价值，但 Fast-LIO 数据管道已验证通过

**下一步修复**: 启动 H1 fullbody controller → 需要 joint_states 双向通信

---

## Phase 3: Fast-LIO 替换 AMCL

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| | 3.1 分析 AMCL 使用方式 | ⏳ | |
| | 3.2 替换方案设计 | ⏳ | |
| | 3.3 新 Launch 配置 | ⏳ | |
| | 3.4 里程计适配 | ⏳ | |

---

## Phase 4: Nav2 配置适配

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| | 4.1 参数调整 | ⏳ | |
| | 4.2 行为树简化 | ⏳ | |
| | 4.3 速度平滑器 | ⏳ | |

---

## Phase 5: G1 真机方案接入

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| | 5.1 差异分析 | ⏳ | |
| | 5.2 碰撞云过滤器 | ⏳ | |
| | 5.3 STVL 评估 | ⏳ | |
| | 5.4 参数对照表 | ⏳ | |

---

## Phase 6: 端到端验证

| 日期 | Step | 状态 | 备注 |
|------|------|------|------|
| | 6.1 单点导航测试 | ⏳ | |
| | 6.2 性能指标 | ⏳ | |
| | 6.3 对比测试 | ⏳ | |
