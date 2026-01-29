#!/bin/bash
set -e

echo "Starting ROS2 environment..."

# 1️⃣ source ROS2
cd /home/robot_arm
source install/setup.bash

# 2️⃣ 启动 display.launch.py（ROS2）
ros2 launch arms_gen2 display.launch.py &
LAUNCH_PID=$!

sleep 8
echo "ros2 launch started successfully!"

# 3️⃣ ROS2 没有 rosnode kill，改用 pkill
#    （按进程名杀 joint_state_publisher）
pkill -f /joint_state_publisher || true

echo "joint_state_publisher killed (if existed)."

wait $LAUNCH_PID
