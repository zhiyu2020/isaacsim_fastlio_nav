# Fast-LIO + Nav2 仿真导航规划方案

> **目标**: 在 H1 仿真场景中，将 GPU Lidar RTX + IMU 传感器加入，用 Fast-LIO 算法替换 AMCL，最终将 G1 真机 Nav2 部署方案接入仿真验证。
> **基准**: 2026-07-08 | Isaac Sim 5.1/6.0 | ROS2 Jazzy | Ubuntu 24.04

---

## 总体架构规划

```
Phase 1-2: 传感器集成
┌─────────────────────────────────────────────────────────┐
│ Isaac Sim (h1_nav2.usd 修改)                             │
│  ┌──────────────────────────────────────────────┐       │
│  │ H1 Robot (已有) + fullbody controller (已有)  │       │
│  │ + RTX Lidar (新增 GPU 3D LiDAR)              │       │
│  │ + IMU (利用已有 /imu 或新增独立 IMU)          │       │
│  │ → /livox/lidar/pointcloud (PointCloud2)     │       │
│  │ → /imu/data (Imu)                            │       │
│  └──────────────────────────────────────────────┘       │
└─────────────────────────────────────────────────────────┘

Phase 3-4: Fast-LIO 替换 AMCL
┌─────────────────────────────────────────────────────────┐
│ ROS2 Jazzy                                               │
│  ┌──────────────────────────────────────────────┐       │
│  │ FAST_LIO (fastlio_mapping)                    │       │
│  │ ← /livox/lidar/pointcloud + /imu/data        │       │
│  │ → /Odometry (替代 AMCL 的 /odom)              │       │
│  │ → /Laser_map (3D 点云地图)                   │       │
│  │ → /path                                       │       │
│  │ → TF: odom → lio_body                         │       │
│  └──────────────────────────────────────────────┘       │
│  ┌──────────────────────────────────────────────┐       │
│  │ Nav2 (保留)                                    │       │
│  │ ← /Odometry (odometry 来源变为 Fast-LIO)     │       │
│  │ ← /scan_stabilized (不变)                     │       │
│  │ → /cmd_vel_nav                                │       │
│  │ 配置变更: 去掉 AMCL, odom_topic 改 Fast-LIO   │       │
│  └──────────────────────────────────────────────┘       │
└─────────────────────────────────────────────────────────┘

Phase 5: G1 真机方案接入
  仿真 Nav2 参数 → 对齐 G1 真机 Nav2 参数
  控制器 RPP → DWB (仿真兼容)
  TF tree 对齐: map → odom → lio_body → pelvis (仿真)
```

---

## Phase 0: 工作空间初始化

### 0.1 创建工作空间结构
```bash
mkdir -p /home/mscape/ros2/IsaacSim-ros_workspaces/fastlio_nav/ws_fastlio_nav/src
```
- 独立于 jazzy_ws 的新 workspace
- 包名: `h1_fastlio_nav`（包含 Fast-LIO + Nav2 集成）

### 0.2 确认环境依赖
- [ ] Isaac Sim 可用 (`/isaac-sim/python.sh` 可执行)
- [ ] ROS2 Jazzy 可用 (`source /opt/ros/jazzy/setup.bash`)
- [ ] jazzy_ws 可编译 (H1 controller 依赖)
- [ ] fastlio_sim 参考项目的关键文件可读取
- [ ] G1 真机 FASTLIO2_ROS2 包可参考

### 0.3 初始化 Git 仓库（可选）
- [ ] fastlio_nav 目录创建 .gitignore
- [ ] 仅提交源文件，不提交 build/install/log

**验证标准**: `ros2 pkg list | grep -E "fast_lio|nav2"` 确认关键包存在

---

## Phase 1: 将 GPU RTX LiDAR + IMU 传感器加入 H1 场景

### 1.1 分析现有 H1 场景传感器
参考文件:
- `/home/mscape/ros2/IsaacSim-ros_workspaces/h1_nav2.usd` (82KB binary USD)
- 已有传感器: mid360 (→ `/scan` LaserScan), IMU (→ `/imu`), D455 深度相机

### 1.2 创建 RTX LiDAR 传感器脚本
基于 `fastlio_sim/scripts/rtx_lidar_backend.py` 创建:

```python
# 关键参数 (从 fastlio_sim 验证过的配置)
emitters = 40          # 激活的激光发射器
rotation_rate = 20     # Hz
max_range = 40.0       # 米
elevation_range = [-7°, 50.5°]  # Mid-360-like VFOV
```

- [ ] 创建 `h1_rtx_lidar.py` — 在 H1 pelvis 上挂载 RTX LiDAR
- [ ] LiDAR mount offset: `pelvis` 坐标系中 `(0.3, 0, 0.8)` (H1 头顶高度约 0.8m)
- [ ] 输出 `/livox/lidar/pointcloud` (PointCloud2, 360° FOV)

### 1.3 配置 IMU 数据
- [ ] 确认 H1 场景已有 `/imu` topic 的数据格式和频率
- [ ] 决定: 复用已有 IMU 还是新增独立 IMU
- [ ] 已有 IMU 可能来自 RealSense D455 (低频/低质量)
- [ ] 推荐: 新增 pelvis 上的独立 IMU (参考 G1 真机 Livox 内置 IMU)

### 1.4 创建 H1 Fast-LIO 传感器包
```
ws_fastlio_nav/src/h1_fastlio_nav/
  config/
    h1_fastlio.yaml         # Fast-LIO 参数
  launch/
    h1_sensors.launch.py    # 传感器启动
    h1_fastlio_mapping.launch.py  # Fast-LIO mapping
```

### 1.5 TF 树设计
```
odom → pelvis (H1 base, 由 Isaac Sim GT 发布)
  ├── livox_frame (RTX LiDAR)
  └── imu_frame (IMU)
```

**验证标准**:
- [ ] `ros2 topic echo /livox/lidar/pointcloud --once` 有 3D 点云
- [ ] `ros2 topic echo /imu/data --once` 有 200Hz IMU
- [ ] `ros2 run tf2_tools view_frames` 显示正确 TF 树
- [ ] RViz 中能看到 360° 3D 点云

---

## Phase 2: Fast-LIO 算法在 H1 仿真场景中跑通

### 2.1 Fast-LIO 安装
参考 `fastlio_sim` 的 FAST_LIO v1 (lidar_type=0, PointCloud2 直连):

- [ ] 克隆/复制 FAST_LIO 到 `ws_fastlio_nav/src/`
- [ ] 编译 (需要 PCL, Eigen, livox_ros_driver2 依赖)
- [ ] 或直接使用 FASTLIO2 (`Downloads/src/FASTLIO2_ROS2`)

### 2.2 配置 Fast-LIO 参数
基于 `fastlio_sim/config/isaacsim_slam.yaml` 修改:

```yaml
common:
  lid_topic: "/livox/lidar/pointcloud"
  imu_topic: "/imu/data"

preprocess:
  lidar_type: 0          # PointCloud2 直连，无需 converter
  scan_line: 4
  blind: 0.5
  scan_rate: 10

mapping:
  acc_cov: 0.01
  gyr_cov: 0.01
  det_range: 100.0
  extrinsic_T: [0.3, 0.0, 0.15]   # LiDAR-IMU 外参 (需计算)
  extrinsic_R: [1.,0.,0., 0.,1.,0., 0.,0.,1.]
```

### 2.3 外参计算 (关键!)
```
H1 pelvis 坐标系:
  LiDAR mount:  (0.3, 0, 0.8)   (头部上方)
  IMU mount:    (0.15, 0, 0.6)  (躯干)

extrinsic_T = pos_LiDAR - pos_IMU
            = (0.3, 0, 0.8) - (0.15, 0, 0.6)
            = (0.15, 0, 0.20)
```
- [ ] 精确测量 H1 场景中的传感器位置
- [ ] 写入 `h1_fastlio.yaml`

### 2.4 启动 Fast-LIO mapping
```bash
# Terminal 1: Isaac Sim (加载 h1_nav2.usd + RTX LiDAR)
# Terminal 2: Fast-LIO
ros2 launch h1_fastlio_nav h1_fastlio_mapping.launch.py rviz:=true
# Terminal 3: 键盘控制
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

**验证标准**:
- [ ] `ros2 topic echo /Odometry` 持续输出 (Fast-LIO 里程计)
- [ ] `/Laser_map` 有 3D 点云地图累积
- [ ] `/path` 显示机器人轨迹
- [ ] RViz 中地图与场景几何对齐
- [ ] 键盘控制移动后，地图正确扩展

---

## Phase 3: Fast-LIO 替换 Nav2 的 AMCL

### 3.1 分析当前 H1 Nav2 的 AMCL 使用方式
从 `h1_navigation/launch/h1_navigation.launch.py`:
- AMCL 订阅 `/scan_stabilized` (LaserScan)
- AMCL 发布 `map → odom` TF
- AMCL 发布 `/amcl_pose`
- Nav2 controller 使用 `/odom` (来自 h1_odom_publisher 的 GT)

### 3.2 替换方案设计
```
替换前:
  map ← AMCL ← /scan_stabilized + /odom (initial pose)
  odom → pelvis (来自 Isaac Sim GT / h1_odom_publisher)

替换后:
  map → odom (静态 TF，Fast-LIO 从 0 建图)
  odom → lio_body (来自 Fast-LIO /Odometry)
  lio_body → pelvis (静态 TF)
```

### 3.3 创建新的 Nav2 Launch 配置
- [ ] 复制 `h1_navigation` 为 `h1_fastlio_nav`
- [ ] 去掉 AMCL 节点及其 lifecycle 依赖
- [ ] 去掉 EKF 模式的代码
- [ ] 去掉 `nav2_startup_waiter` (不再需要 initialpose)
- [ ] 修改 `odom_topic` 为 Fast-LIO 输出
- [ ] 修改 global_frame: `map` (静态), local_costmap global_frame: `odom`

### 3.4 Fast-LIO 里程计适配
```
Fast-LIO 输出:
  /Odometry (nav_msgs/Odometry): odom → lio_body

需要发布:
  odom → pelvis TF (静态，或 lio_body → pelvis 静态 + odom → lio_body 动态)

方案: 
  fastlio_odom_adapter 节点 (参考 G1 真机方案)
  - 订阅 /Odometry 
  - 发布 TF: odom → lio_body
  - 发布静态 TF: lio_body → pelvis  
  - 重新发布 /fastlio/body_odom (以 pelvis 为 child_frame)
```

**验证标准**:
- [ ] `ros2 run tf2_tools view_frames` 显示完整 TF 链
- [ ] Nav2 lifecycle 节点全部 active
- [ ] RViz 中 local_costmap 显示正常 (不再依赖 scan)
- [ ] 指定 goal 后 planner 生成路径

---

## Phase 4: Nav2 配置适配 Fast-LIO

### 4.1 参数调整
```yaml
# 关键修改:
controller_server:
  ros__parameters:
    odom_topic: "/fastlio/body_odom"     # ← 改为 Fast-LIO 里程计

local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: "odom"               # ← AMCL 之前是 map，现在用 odom
      robot_base_frame: "pelvis"
      
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: "map"                # ← 保持不变
      robot_base_frame: "pelvis"

# 去掉 amcl 相关参数段
# 去掉 amcl lifecycle 依赖
```

### 4.2 行为树简化
- [ ] 不使用 recovery 中的 spin/backup (H1 RL policy 不支持)
- [ ] 或使用 G1 真机的 `g1_navigate_to_pose_no_recovery.xml`

### 4.3 速度平滑器保留
- [ ] velocity_smoother 链: `/cmd_vel_nav` → smooth → `/cmd_vel`
- [ ] H1 仿真约束: max_vel_x=0.4, 无横向/后退

**验证标准**:
- [ ] `ros2 topic echo /cmd_vel` 有正常的平滑速度输出
- [ ] `ros2 topic echo /plan` 能生成全局路径
- [ ] `ros2 topic echo /local_plan` 能生成局部路径

---

## Phase 5: 接入 G1 真机 Nav2 方案

### 5.1 差异分析

| 项目 | H1 仿真 (当前) | G1 真机 | 仿真适配 |
|------|---------------|---------|---------|
| 定位 | AMCL | Fast-LIO2 + Localizer | Fast-LIO (已完成 Phase 3) |
| 控制器 | DWB | RPP | 保留 DWB (仿真兼容) 或转 RPP |
| 里程计 | `/odom` (GT) | `/fastlio2/body_odom` | `/fastlio/body_odom` |
| TF 链 | map→odom→pelvis | map→odom→lio_body→base_link | map→odom→lio_body→pelvis |
| costmap 观察 | `/scan_stabilized` | `/fastlio2/collision_cloud` (STVL) | `/fastlio/collision_cloud` |
| 安全桥 | 无 (仿真) | cmd_vel_safety_bridge | 不需要 (仿真) |
| 运动桥 | 无 (直发 cmd_vel) | g1_nav_cmd_bridge→Unitree API | 不需要 (仿真) |
| 行为树 | spin/backup/wait | no_recovery | 简化版 |

### 5.2 创建碰撞云过滤器
参考 G1 真机的 `collision_cloud_filter.py`:
- [ ] 输入: `/fastlio/body_cloud` (Fast-LIO body frame 点云)
- [ ] 过滤: min_z=-1.35, max_z=1.20, min_range=0.1, max_range=30
- [ ] 降采样: 0.01m voxel, max 8000 pts
- [ ] 输出: `/fastlio/collision_cloud`

### 5.3 评估是否用 STVL
- [ ] 仿真场景: VoxelLayer 更简单 (无 STVL 依赖)
- [ ] 若保留 `/scan_stabilized` 作为障碍物源，维持现有 costmap 配置
- [ ] 长期: 迁移到 STVL + collision_cloud (对齐真机)

### 5.4 创建参数对照表
- [ ] 将 G1 真机 `nav2_params_unitree_foxy.yaml` 映射为仿真参数
- [ ] 速度限制保留 H1 仿真约束 (0.4 m/s, 无横移)
- [ ] robot_radius 保留 H1 尺寸 (0.35m)

**验证标准**:
- [ ] 可以使用 `g1_nav2_bringup` 的行为树文件
- [ ] `/fastlio/collision_cloud` 正常发布
- [ ] costmap 正确反映障碍物

---

## Phase 6: 端到端验证

### 6.1 单点测试
- [ ] H1 从 (0,0) 导航到 (5,0) — 直线行走
- [ ] H1 从 (0,0) 导航到 (5,5) — 斜线行走
- [ ] H1 绕障碍物 (如有)
- [ ] H1 从 (0,0) 导航到 (-3,2) — 含转弯

### 6.2 性能指标
- [ ] Fast-LIO 里程计漂移: < 0.1m / 10m 行走
- [ ] Nav2 路径规划时间: < 500ms
- [ ] 目标到达精度: xy < 0.3m, yaw < 0.3rad
- [ ] Fast-LIO 帧率: ≥ 10Hz
- [ ] IMU 频率: ≥ 200Hz

### 6.3 对比测试
- [ ] AMCL 模式 vs Fast-LIO 模式 (同路径)
- [ ] GT odom vs Fast-LIO odom (误差分析)
- [ ] `/scan_stabilized` 模式 vs `/collision_cloud` 模式

**最终验证标准**:
- [ ] 仿真场景中 H1 能自主导航到指定目标
- [ ] Fast-LIO 建图与场景几何一致
- [ ] Nav2 行为树正确执行
- [ ] 所有 lifecycle 节点正常 (无 crash/timeout)

---

## Phase 7: G1 真机方案完整接入 (高级目标)

### 7.1 本地化器接入
- [ ] 添加 Fast-LIO2 `localizer_node` (ICP + ScanContext 重定位)
- [ ] 实现 `map → odom` 动态发布 (替代静态 TF)
- [ ] 预建 3D 地图 → 2D 占据栅格转换 (参考 `convert_map_to_nav2.sh`)

### 7.2 运动桥接
- [ ] 创建仿真版 `g1_nav_cmd_bridge` (将 cmd_vel 转为 H1 可用的格式)
- [ ] 或创建仿真版 H1 walk controller 直接接收 cmd_vel

### 7.3 完整 workflow
```
建图:  (Phase 2 已验证)
保存:  save PCD/PGO → convert to Nav2 map
定位:  Fast-LIO + Localizer → global localization
导航:  Nav2 + Fast-LIO odom + map → 自主导航
```

---

## 快速参考: 关键文件和路径

| 用途 | 路径 |
|------|------|
| 本项目根目录 | `/home/mscape/ros2/IsaacSim-ros_workspaces/fastlio_nav/` |
| 新 workspace | `ws_fastlio_nav/` |
| 参考: fastlio_sim | `/home/mscape/ros2/fastlio_sim/` |
| 参考: H1 Nav2 | `/home/mscape/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/h1_navigation/` |
| 参考: G1 真机 | `/home/mscape/Downloads/src/` |
| 参考: H1 USD | `/home/mscape/ros2/IsaacSim-ros_workspaces/h1_nav2.usd` |
| 参考: H1 控制器 | `/home/mscape/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/humanoid_locomotion_policy_example/` |
| 调试手册 | `/home/mscape/ros2/fastlio_sim/docs/IsaacSim_FASTLIO_调试手册.md` |

## 已知陷阱 (来自 fastlio_sim 调试经验)

1. **外参符号**: `extrinsic_T` = LiDAR_in_IMU_frame, 不是 IMU_in_LiDAR
2. **IMU 加速度单位**: Isaac Sim 输出 m/s², 不需要 ×10 (G1 真机 Livox IMU 需 ×10)
3. **LiDAR 旋转**: RTX LiDAR 需要 rotation_rate > 0 才能 360° 扫描
4. **时间同步**: `time_sync_en: false` 用于仿真 (LiDAR 和 IMU 时间戳来自同一时钟)
5. **TF 发布速率**: Fast-LIO 的 TF 发布频率需与 costmap 更新频率匹配
6. **Lifecycle 顺序**: 去掉 AMCL 后 lifecycle_manager node_names 必须同步更新
