#!/usr/bin/env bash
ROS_SETUP="/opt/ros/$(ls /opt/ros | head -n1)/setup.bash"
P="$HOME/gz_yolo_project"
SW="GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1"

pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f yolo_node.py; pkill -f capture_node.py
pkill -f mission_node.py; pkill -f teleop_twist_keyboard; pkill -f auto_explore.py
pkill -f online_async_launch; pkill -f async_slam_toolbox_node; pkill -f rviz2
pkill -f static_transform_publisher
sleep 1

python3 $P/scripts/make_ball_maze.py $1

source "$P/scripts/tabs.sh"
touch "$TABDIR/RUNNING"

open_term "1 Server" "$SW gz sim -r -s --headless-rendering $P/worlds/maze_balls.sdf"
sleep 4
open_term "2 Gazebo Window" "$SW gz sim -g --render-engine-gui ogre"
sleep 2
open_term "3 Bridge + TF" "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.12 --frame-id base_link --child-frame-id lidar_link & ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' '/camera@sensor_msgs/msg/Image[gz.msgs.Image' '/model/car/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' --ros-args -r /model/car/tf:=/tf"
sleep 5
open_term "4 SLAM Toolbox" "ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$P/config/slam_params.yaml use_sim_time:=true"
sleep 4
open_term "5 RViz" "$SW rviz2 -d $P/config/slam.rviz --ros-args -p use_sim_time:=true"
sleep 4
open_term "6 Capture" "python3 $P/nodes/capture_node.py"
open_term "7 YOLO" "source $HOME/yolo_env/bin/activate; python3 $P/nodes/yolo_node.py --ros-args -p image_topic:=/camera"
sleep 10
open_term "8 Mission" "python3 $P/nodes/mission_node.py --ros-args -p use_sim_time:=true -p min_size_px:=55.0 -p spin_min_px:=30.0"
sleep 2
open_term "9 Auto Explore" "python3 $P/nodes/auto_explore.py --ros-args -p use_sim_time:=true"
echo "Mission started. Photos go to $P/captures. Stop with finish_slam.sh"
