# H1 Fast-LIO Nav — 项目状态压缩 (2026-07-08 17:00)

## 目标
H1仿真中, RTX Lidar+IMU → Fast-LIO → 替换AMCL → Nav2导航

## 已完成
- Phase 0: Docker环境确认 ✅
- Phase 1: 传感器集成 ✅ (/livox/lidar/pointcloud, /imu/data, TF)
- Phase 2: Fast-LIO mapping ✅ (/Odometry, /Laser_map 21k+pts, TF camera_init→body)

## 当前阻塞: Phase 2.5 机器人坠落
**根因**: `h1_nav2.usd` 场景 action graph 未发布 `/joint_states` 和 `/imu`

**已尝试**:
1. ❌ `python.sh` — isaacsim.ros2.bridge extension 无法加载
2. ✅ `isaac-sim.sh --exec` full kit — extension 加载成功 (4.12.4)
3. ❌ 但场景节点 `ROS2PublishJointState`/`ROS2SubscribeJointState` 未工作
   - Camera topics 正常 (场景内置 OmniGraph 节点)
   - `/joint_states` 和 `/imu` 始终缺失
   - 场景可能基于旧版 Isaac Sim 构建，节点类型不兼容

**h1_fullbody_controller 需求**: joint_states + imu → joint_command (RL policy, 50Hz)

## 运行环境 (当前)
```
T1: h1_ros2_bridge.py ✅ TCP 9876 → /livox/lidar/pointcloud, /imu/data, TF
T2: isaac-sim.sh full kit ✅ (bridge ext loaded, scene loaded, RTX LiDAR ready)
    ⚠️ exec script 一次性的, bridge断连即退出
T3: fast_lio mapping ⏸️
H1 controller: ❌ (/joint_states 缺失)
```

## 新增脚本
- `scripts/h1_fastlio_exec.py` — isaac-sim.sh --exec 版本 (无需创建SimulationApp)

## 下一步 (3个选项)
**A. 修复场景 action graph**: 在 h1_nav2.usd 中重建 ROS2PublishJointState 节点（需GUI操作）
**B. TCP Bridge 扩展**: 在 exec script 中读 articulation joint states → TCP → bridge 发布 /joint_states
**C. 隔离推进**: 先跳过控制器问题，用静态场景验证 Fast-LIO→Nav2 (Phase 3-4)
