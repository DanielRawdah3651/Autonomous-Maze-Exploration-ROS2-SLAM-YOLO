#!/usr/bin/env bash
ROS_SETUP="/opt/ros/$(ls /opt/ros | head -n1)/setup.bash"
P="$HOME/gz_yolo_project"
SW="GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1"
SHOW_GAZEBO=1

pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f yolo_node.py; pkill -f capture_node.py
pkill -f teleop_twist_keyboard; pkill -f auto_explore.py; pkill -f online_async_launch
pkill -f async_slam_toolbox_node; pkill -f rviz2; pkill -f static_transform_publisher
sleep 1

source "$HOME/gz_yolo_project/scripts/tabs.sh"
touch "$TABDIR/RUNNING"

open_term "1 Server" "$SW gz sim -r -s --headless-rendering $P/worlds/maze_world.sdf"
sleep 4
if [ "$SHOW_GAZEBO" = "1" ]; then
  open_term "2 Gazebo Window" "$SW gz sim -g --render-engine-gui ogre"
  sleep 2
fi
open_term "3 Bridge + TF" "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.12 --frame-id base_link --child-frame-id lidar_link & ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' '/model/car/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' --ros-args -r /model/car/tf:=/tf"
sleep 5
open_term "4 SLAM Toolbox" "ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$P/config/slam_params.yaml use_sim_time:=true"
sleep 4
open_term "5 RViz" "$SW rviz2 -d $P/config/slam.rviz --ros-args -p use_sim_time:=true"
sleep 6
open_term "6 Auto Explore" "python3 $P/nodes/auto_explore.py --ros-args -p use_sim_time:=true"
echo "SLAM started. Finish with: ~/gz_yolo_project/scripts/finish_slam.sh"
