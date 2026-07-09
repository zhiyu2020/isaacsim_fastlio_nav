## 上下文
目前已经实现了GPU Lidar RTX 仿真lidar + IMU 可以在isaac sim仿真平台中跑通Fast lio2算法; Unitree H1+Nav2场景也搭建完成;  Unitree  G1的真机导航部署方案也有。
我需要搭建的仿真GPU Lidar + IMU传感器加入到Unitree H1 + Nav2仿真场景，将仿真的Nav2(amcl)替换成基于fast-lio算法的导航方案。
我想要一套可以操作逐步验证的规划方案。

## 目标
最终目标是在仿真场景中完成Unitree G1的nav2真机部署方案，用于快速验证。考虑到G1未适配到仿真场景，且没有G1适配的运动控制模型，目标改为如下:
基于已有的H1 + nav2场景，先将GPU Lidar + IMU传感器加入到场景中;
接着尝试用fast-lio算法在该场景中跑通;
接着尝试将整套真机部署的nav2方案替换到仿真算法中去；
H1 + nav2仿真场景能跑通真机部署的导航方案.

## 预期
重新构建一个仿真项目，所有参数内容从0开始搭建。
所有项目都在/home/mscape/ros2/IsaacSim-ros_workspaces/fastlio_nav中运作
项目在docker 容器中35cf366918e7运行
`docker exec -it 35cf366918e7 /bin/bash`
## 参考项目

GPU lLidar + IMU项目:  /home/mscape/ros2/fastlio_sim
真机导航部署方案代码: /home/mscape/Downloads/src
H1+Nav2场景仿真: /home/mscape/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/h1_navigation
场景仿真: /home/mscape/ros2/IsaacSim-ros_workspaces/h1_nav2.usd

docker环境中的路径:
/home/mscape/ros2/fastlio_sim -> /workspace/ros2/fastlio_sim
/home/mscape/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/h1_navigation -> /workspace/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/h1_navigation
/home/mscape/ros2/IsaacSim-ros_workspaces/h1_nav2.usd -> /workspace/ros2/IsaacSim-ros_workspaces/h1_nav2.usd
真机导航部署方案代码: /home/mscape/Downloads/src -> /workspace/ros2/g1_fastlio
H1运动控制代码: /home/mscape/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/humanoid_locomotion_policy_example -> /workspace/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/humanoid_locomotion_policy_example
H1强化学习运动控制方案: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_rl_controller.html
- docker中先进入目录`/workspace/ros2/IsaacSim-ros_workspaces/jazzy_ws`, 然后`source install/setup.bash`
`ros2 launch h1_fullbody_controller h1_fullbody_controller.launch.py` 可以进入运动控制模式 然后开启play
再执行`ros2 run teleop_twist_keyboard teleop_twist_keyboard`模式后 会控制机器人H1的方向
## 结果
我想要一套可以操作逐步验证的规划方案。先在项目中记录作为skill.
每个流程和实验可以根据当前结果记录信息，信息要简单压缩。
记得及时压缩上下文，方便claude能及时读取压缩信息，知道项目的进展。


## 目前进展
Phase 1 ✅: RTX Lidar+IMU 传感器集成，数据经TCP→ROS2发布正常
Phase 2 ✅: Fast-LIO mapping 跑通 (/Odometry, /Laser_map 21k+pts, TF camera_init→body)
Phase 2.5 ⚠️: 机器人坠落 — /joint_states 缺失, h1_fullbody_controller 无法启动
  - isaacsim.ros2.bridge extension 已通过 isaac-sim.sh full kit 成功加载
  - 但 h1_nav2.usd 场景的 joint_states action graph 节点不工作
  - 需决定: 修复场景 action graph / TCP桥接joint_states / 先推进Phase 3-4

需要使用H1运动控制模型来实现整个正常H1行走逻辑 参考项目路径/home/mscape/ros2/IsaacSim-ros_workspaces/jazzy_ws/src/humanoid_locomotion_policy_example