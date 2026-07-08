#!/bin/bash
# ============================================================================
# H1 Fast-LIO 仿真 — 一键启动 (在 isaac-sim 容器内运行)
# ============================================================================
# 数据流:
#   Isaac Sim (h1_fastlio_exec.py)
#     ├─ 统一 /imu + /joint_states 时间戳  ── 让 H1 控制器可驱动
#     ├─ /joint_states /imu /joint_command ── H1 fullbody controller
#     └─ RTX LiDAR + IMU ──TCP──► h1_ros2_bridge.py
#                                    └─ /livox/lidar/pointcloud, /imu/data ──► Fast-LIO
#
# 用法 (容器内):
#   bash /workspace/ros2/IsaacSim-ros_workspaces/fastlio_nav/scripts/start_fastlio.sh
# ============================================================================
set -e

SCRIPTS="/workspace/ros2/IsaacSim-ros_workspaces/fastlio_nav/scripts"
CONFIG="/workspace/ros2/IsaacSim-ros_workspaces/fastlio_nav/config"
GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
banner(){ echo -e "${CYAN}========== $1 ==========${NC}"; }

# ---- Step 0: 清理旧进程 + 释放端口 9876 ----
banner "Step 0: 清理"
pkill -f "isaac-sim.sh"     2>/dev/null || true
pkill -f "h1_fastlio_exec"  2>/dev/null || true
pkill -f "h1_ros2_bridge"   2>/dev/null || true
sleep 2
fuser -k 9876/tcp 2>/dev/null || true
echo "  清理完成"

# ---- Step 1: T1 ROS2 Bridge (TCP -> ROS2) ----
banner "Step 1: ROS2 Bridge"
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
nohup python3 "$SCRIPTS/h1_ros2_bridge.py" > /tmp/bridge.log 2>&1 &
sleep 3
echo -e "  ${GREEN}bridge 已启动${NC} (日志: /tmp/bridge.log)"

# ---- Step 2: T2 Isaac Sim (场景+时间戳修复+RTX LiDAR+流) ----
banner "Step 2: Isaac Sim"
export ROS_DISTRO=jazzy
export OMNI_KIT_ALLOW_ROOT=1
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/lib
source /isaac-sim/setup_ros_env.sh
nohup /isaac-sim/isaac-sim.sh --allow-root \
    --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge \
    --exec "$SCRIPTS/h1_fastlio_exec.py" > /tmp/isaac.log 2>&1 &
echo -e "  ${GREEN}Isaac Sim 启动中${NC} (日志: /tmp/isaac.log, 首次加载 ~30-60s)"

# ---- Step 3: 等待话题就绪 ----
banner "Step 3: 等待传感器话题"
echo -n "  等待 /livox/lidar/pointcloud ..."
for i in $(seq 1 60); do
  if ros2 topic list 2>/dev/null | grep -q "/livox/lidar/pointcloud"; then
    echo -e " ${GREEN}OK${NC} ($((i*2))s)"; break
  fi; echo -n "."; sleep 2
done

# ---- 完成提示 ----
banner "启动完成 — 下一步 (手动)"
echo ""
echo -e "${YELLOW}# T3: Fast-LIO 建图${NC}"
echo "  source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash"
echo "  ros2 launch fast_lio mapping.launch.py \\"
echo "      config_path:=$CONFIG config_file:=h1_fastlio.yaml rviz:=true"
echo ""
echo -e "${YELLOW}# T4: 驱动 H1 走动 (让地图增长)${NC}"
echo "  ros2 launch h1_fullbody_controller h1_fullbody_controller.launch.py"
echo "  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.3}}\" -r 10"
echo ""
echo -e "${YELLOW}# 验证数据管道${NC}"
echo "  bash $SCRIPTS/verify_fastlio.sh"
echo ""
echo -e "${YELLOW}# 日志${NC}"
echo "  tail -f /tmp/isaac.log   /   tail -f /tmp/bridge.log"
