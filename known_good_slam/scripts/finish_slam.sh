#!/usr/bin/env bash
source /opt/ros/$(ls /opt/ros | head -n1)/setup.bash
P="$HOME/gz_yolo_project"; mkdir -p "$P/maps"
NAME="$P/maps/room_$(date +%Y%m%d_%H%M%S)"
pkill -f auto_explore.py; sleep 1
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
echo "Saving map..."
timeout 40 ros2 run nav2_map_server map_saver_cli -f "$NAME" || echo "Map save failed"
ls -l "$NAME".* 2>/dev/null
pkill -f rviz2; pkill -f online_async_launch; pkill -f async_slam_toolbox_node
pkill -f static_transform_publisher; pkill -f parameter_bridge; pkill -f "gz sim"
echo "Finished."
rm -f /tmp/gz_tabs/RUNNING
