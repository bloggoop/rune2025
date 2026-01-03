#!/bin/bash
source install/setup.sh

while true; do
    echo "====== 新一轮 ======"

    ros2 bag play rosbag2_2026_01_02-08_26_51/ &
    BAG_PID=$!

    ros2 launch launch/sentry_autoaim.launch.py

    wait $BAG_PID   # 等 rosbag 自己播完
    sleep 2
done
