#!/bin/bash
# ============================================================================
# Fast-LIO 验证脚本 — 检查所有数据管道是否正常
# 用法: bash /workspace/ros2/IsaacSim-ros_workspaces/fastlio_nav/scripts/verify_fastlio.sh
# ============================================================================
source /opt/ros/jazzy/setup.bash

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
pass=0; fail=0

check() {
    local label="$1"; shift
    echo -n "  $label ... "
    if "$@" 2>/dev/null; then
        echo -e "${GREEN}PASS${NC}"
        ((pass++))
    else
        echo -e "${RED}FAIL${NC}"
        ((fail++))
    fi
}

echo "============================================"
echo "  Fast-LIO 仿真环境验证"
echo "  $(date)"
echo "============================================"
echo ""

# ---- 传感器输入 ----
echo -e "${CYAN}[传感器输入]${NC}"
check "/livox/lidar/pointcloud" ros2 topic echo /livox/lidar/pointcloud --once --timeout 5 --field header > /dev/null
check "/imu/data"               ros2 topic echo /imu/data --once --timeout 5 | grep -q angular_velocity
check "/clock"                  ros2 topic echo /clock --once --timeout 3 | grep -q sec

# ---- Fast-LIO 节点 ----
echo ""
echo -e "${CYAN}[Fast-LIO 节点]${NC}"
check "/laser_mapping node"     ros2 node list | grep -q laser_mapping

# ---- Fast-LIO 输出 ----
echo ""
echo -e "${CYAN}[Fast-LIO 输出]${NC}"
check "/Odometry"               ros2 topic echo /Odometry --once --timeout 8 | grep -q pose
check "/Laser_map"              ros2 topic echo /Laser_map --once --timeout 8 | grep -q frame_id
check "/cloud_registered"       ros2 topic echo /cloud_registered --once --timeout 5 | grep -q frame_id
check "/tf (camera_init→body)"  ros2 run tf2_ros tf2_echo camera_init body --timeout 5 2>&1 | grep -q "Translation"

# ---- 统计 ----
echo ""
echo -e "${CYAN}[数据统计]${NC}"
echo "  LiDAR 频率:"
ros2 topic hz /livox/lidar/pointcloud --timeout 5 2>&1 | tail -1 || echo "  (需要更长时间测量)"

echo ""
echo "  Laser_map 点数:"
ros2 topic echo /Laser_map --once --field width --timeout 5 2>&1 || echo "  N/A"

echo ""
echo "============================================"
echo -e "  结果: ${GREEN}$pass PASS${NC} / ${RED}$fail FAIL${NC}"
echo "============================================"

if [ $fail -eq 0 ]; then
    echo -e "${GREEN}✅ Fast-LIO 仿真管道全部正常！${NC}"
    exit 0
else
    echo -e "${RED}⚠️  有 $fail 项检查失败，请检查日志${NC}"
    exit 1
fi
